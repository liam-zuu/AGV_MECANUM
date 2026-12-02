#ifdef S06_LOAD

#include "s06_load.h"
#include "build_id_gen.h"            // FW_GIT_SHA, FW_GIT_DIRTY, FW_ENV: scripts/build_id.py sinh lúc build
#include "imu/imu.h"
#include "encoder/encoder.h"
#include "motor/motor.h"
#include "logger/logger.h"
#include "wifi/wifi.h"
#include "traj_receiver/traj_receiver.h"
#include "esp_timer.h"
#include "driver/gptimer.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "driver/temperature_sensor.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "hal/gpio_ll.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <fcntl.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "S06";

// ─────────────────────────────────────────────────────────────────────────────
// Dòng gửi về Pi (UDP S06_EVT_PORT, nhiều dòng một gói, mỗi dòng kết thúc '\n'):
//   J,qseq,t_us,kind,queued,sseq,epoch                      report IMU tại cổng nhận SPI (sensor_event_cb,
//                                                           trước update_data; Liam 29/10 "đếm ở cổng SPI")
//   I,qseq,t_us,kind,applied,sseq,epoch,n,lib_n,v0,v1,v2    report IMU tại callback ứng dụng (kind 1 accel,
//                                                           2 gyro, 8 game RV; giá trị float đủ chữ số)
//   R,qseq,t_us,reset_count                                 thông báo reset hoàn tất ESP32 nhận [V4-1]
//   P,qseq,t_before,t_after,wheel,speed,gpioA,cmpA,gpioB,cmpB,run   một lần ghi compare [L7-13]
//   E,eseq,t_before,t_after,fl,fr,rl,rr,run                 đọc count 4 bánh, mỗi 1 ms trong lượt [Y1, Z6]
//     run: số thứ tự lượt (1, 2, … từ khi bật; 0 = chưa có lượt nào), cũng có ở #run_start/#run_end/
//     #run_stats (run=): Pi gắn dòng E, P và số đếm với đúng lượt (manifest lượt, Codex Sol vòng 3 S58).
//     Dòng J, I, R, S không mang run: chúng chạy liên tục, chọn theo khoảng thời gian của lượt.
//   S,qseq,t_us,run,ev_qdrop,enc_ovf,imu_rx,imu_cbq,imu_mutex,gyro_gap_max_us,relay_ok,relay_bad,
//     log_qdrop,log_send_err,ev_send_err,temp_c             thống kê mỗi 1 s; temp_c: cảm biến nhiệt trong
//                                                           chip ESP32-S3, °C, "nan" khi không đọc được
//                                                           (T5, Liam 30/10; không phải nhiệt độ môi trường)
//   T3,qseq,t_us,src,gpio,lvl,gseq,run                      một cạnh chân (ISR GPIO, t_us = esp_timer trong ISR;
//                                                           S06 T3, thiết kế 2026-11-15_Thiet_ke_S06_T3_danh_dau_v1
//                                                           mục 3; định dạng CODE đồng ý 17/11):
//     src M: cạnh lên chân đánh dấu Pi (GPIO38), mọi lượt và ngoài lượt (đồng hồ ESP32 ↔ Pi);
//     src D: mọi cạnh PF3 của H7 (GPIO36; H7 đảo PF3 sau mỗi lần hẹn lại CCR), chỉ trong lượt t3;
//     src N: cạnh encoder đầu tiên của từng chân trong S06_T3_ENC_WIN_US sau một cạnh D (mỗi chân một
//            lần), chỉ trong lượt t3;
//     src O: ESP32 đảo GPIO39 (t_us lấy ngay TRƯỚC lệnh ghi), src L: cạnh đó tới GPIO37 qua dây nối tắt
//            (L − O = trễ ngắt GPIO cộng lệnh ghi, cận trên), mỗi S06_T3_LOOP_US, trong lượt t3 và lượt
//            heavy (hiệu chuẩn trễ ISR khi đủ tải, spec mục 4.1; Liam 17/11 "Bật cả trong heavy");
//     lvl: mức chân đọc trong ISR (O: mức vừa ghi); gseq: số thứ tự bộ ghi cạnh, tăng cả khi vòng đệm
//     đầy (hở gseq = cạnh mất trước khi gửi, đếm thêm ở t3_ovf_run của #run_stats; #run_stats cũng có
//     t3_g0, t3_g1: mọi bản ghi của lượt có gseq trong (t3_g0; t3_g1]); run: lượt đang chạy, 0 = ngoài
//     lượt. Hồ sơ t3: Liam 17/11, CODE_S06, "Hồ sơ t3 riêng (Recommended)".
//   #fw,..  #run_start,..  #run_end,..  #ack,..             dòng văn bản, cuối dòng có qseq=
//                                                           (#run_start có imu_init, imu_init_ms: T4 (1);
//                                                           ngay sau #run_end: #run_stats,log_send_err_run,
//                                                           enc_reads_run)
// qseq: tăng liên tục cho mọi dòng trừ E; eseq: riêng dòng E. Pi thấy chỗ hở = mất trên đường UDP.
// Mất trước khi gửi (hàng đợi đầy, vòng đệm encoder đầy) đếm ở ev_qdrop, enc_ovf; #run_end báo số
// tăng trong lượt (*_run); > 0 thì lượt không đủ điều kiện đo (spec S06 §4.3). Sự kiện IMU chỉ đẩy khi
// tx_task đã có socket, để hàng đợi không đầy lúc chờ WiFi khởi động.
// ─────────────────────────────────────────────────────────────────────────────

#ifndef S06_DEST_IP
#define S06_DEST_IP        LOGGER_PC_IP
#endif
#define S06_EVT_PORT       5007
#define S06_CMD_PORT       5011
#define S06_QLEN           160            // phần tử ~270 byte (dòng văn bản tới 256 ký tự)
#define S06_ENC_RING       1024           // 1 s đọc ở 1 kHz
#define S06_ENC_PERIOD_US  1000           // Q-S1, Liam chốt 29/10
#define S06_HEAVY_SWAP_US  15000000LL     // khối tải nặng: đổi vai 2 bánh 0,5 / 2 bánh 0,03 mỗi 15 s [Z8]
#define S06_T6_HOLD_US     1000000LL      // T6: giữ mỗi mức 1 s (≥ 100 frame bỏ + 200 frame chấm) [ĐỀ XUẤT]
#define S06_STAT_US        1000000LL

// T3 (thiết kế T3 mục 3; chân: thiết kế env §9, Liam 31/10 "Theo khuyến nghị")
#define S06_T3_PIN_MARK    38             // ← Pi GPIO17 (chân 11), chân đánh dấu
#define S06_T3_PIN_DBG     36             // ← H7 PF3
#define S06_T3_PIN_LOOP_O  39             // → nối tắt tới GPIO37
#define S06_T3_PIN_LOOP_I  37
#define S06_T3_RING        512            // ≥ 0,5 s ở nhịp T3 lớn nhất (1 D + 8 N mỗi bậc, bậc cách ≥ 50 ms)
#define S06_T3_ENC_WIN_US  11000          // cửa sổ ghép lớn nhất 10,5 ms (2 rad/s) + biên
#define S06_T3_LOOP_US     100000         // nhịp đo trễ ngắt (GPIO39 → GPIO37) trong lượt t3

enum { PROF_ZERO = 0, PROF_HEAVY, PROF_T6, PROF_T3 };
static const char *const PROF_NAME[] = { "zero", "heavy", "t6", "t3" };

// ─── Hàng đợi sự kiện ────────────────────────────────────────────────────────
enum { EV_IMU = 1, EV_PWM, EV_TEXT };
typedef struct {
    uint8_t kind;
    union {
        imu_event_t imu;
        struct { motor_set_info_t m; uint8_t wheel; int16_t speed; uint16_t run; } pwm;
        char text[256];
    } u;
} s06_ev_t;

static QueueHandle_t     s_q;
static temperature_sensor_handle_t s_tsens;   // NULL khi cài không được: dòng S ghi "nan"
static volatile bool     s_tx_ready;
static volatile uint32_t s_ev_qdrop;
static volatile uint32_t s_ev_send_err;

// ─── Vòng đệm đọc encoder (một nơi ghi: ISR GPTimer lõi 1; một nơi đọc: tx_task lõi 1) ─
typedef struct { int64_t t_b; int32_t dur; int32_t c[4]; uint16_t run; } enc_rd_t;
static enc_rd_t          s_ring[S06_ENC_RING];
static volatile uint32_t s_ring_head, s_ring_tail;
static volatile uint32_t s_enc_ovf;
// Số lần đọc count trong lượt, đếm ở nơi đọc (kể cả lần vòng đệm đầy): #run_stats báo enc_reads_run để
// Pi so số dòng E nhận được với số producer đã đọc, thấy cả mất đầu/đuôi (Codex Sol vòng 2/2 S41)
static uint32_t s_enc_reads;

// ─── Vòng đệm cạnh chân T3 (nơi ghi: ISR GPIO và callback esp_timer; nơi đọc: tx_task) ──────
// T3C-1, T3C-4 (Codex vòng 1, Liam 17/11 "Sửa 12 + vòng 2"): dịch vụ ISR GPIO do thư viện BNO08x cài trong
// imu_lib_init_task (xTaskCreate không ghim lõi, imu.cpp), nên ISR có thể chạy ở lõi 1 trong khi callback
// esp_timer chạy ở lõi 0 và t3_set chạy ở control_task. Mọi lần đọc cờ lượt + ghi vòng đệm + mở/đóng chân đi
// trong cùng khóa s_t3_mux: một nơi ghi tại một thời điểm, và khi t3_set trả về thì không ISR nào còn đang
// làm dở việc của lượt cũ.
typedef struct { int64_t t_us; uint32_t gseq; uint16_t run; char src; uint8_t gpio; uint8_t lvl; } t3_ev_t;
static t3_ev_t           s_t3_ring[S06_T3_RING];
static volatile uint32_t s_t3_head, s_t3_tail;
static portMUX_TYPE      s_t3_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t          s_t3_gseq, s_t3_ovf;  // trong s_t3_mux
static bool              s_t3_on;              // lượt t3 đang chạy: ngắt D, N bật (trong s_t3_mux)
static bool              s_t3_loop_on;         // cặp O → L đang chạy: lượt t3 và lượt heavy (trong s_t3_mux)
static uint16_t          s_t3_run;             // run của lượt đang chạy (mọi hồ sơ), 0 = ngoài lượt
static int64_t           s_t3_enc_deadline;    // hết hạn ghi cạnh N của lần mở gần nhất
static uint32_t          s_t3_loop_lvl;
static uint32_t          s_t3_g0, s_t3_g1;     // T3C-11: gseq cuối trước lượt, gseq cuối của lượt
static const uint8_t T3_ENC_PINS[8] = { FL_ENC_A, FL_ENC_B, FR_ENC_A, FR_ENC_B,
                                        RL_ENC_A, RL_ENC_B, RR_ENC_A, RR_ENC_B };

// Bật ngắt một chân: xóa cờ cạnh cũ (cạnh lúc ngắt đang tắt không được ghi thành cạnh mới) rồi bật.
// Dùng HAL trực tiếp (không khóa riêng, gọi được trong ISR); trên ESP32-S3 int_ena không theo lõi (gpio_ll).
// Giới hạn (T3C-2, Liam 17/11 "Ghi giới hạn"): cạnh encoder rơi giữa lúc PF3 đổi và lúc ISR D chạy tới đây bị
// xóa, nên (ii) báo cạnh kế; vùng mù = trễ ISR của D + chờ khóa s_t3_mux, ghi bản ghi và mở chân tới chân này
// (phần sau trễ ISR chưa đo; T3C-R2-3). (ii) chỉ báo số.
static inline void t3_pin_on(uint32_t pin) {
    if (pin < 32) gpio_ll_clear_intr_status(&GPIO, 1u << pin);
    else gpio_ll_clear_intr_status_high(&GPIO, 1u << (pin - 32));
    gpio_ll_intr_enable_on_core(&GPIO, 0, pin);
}

static inline void t3_pin_off(uint32_t pin) { gpio_ll_intr_disable(&GPIO, pin); }

// Ghi một cạnh; gọi khi đang giữ s_t3_mux.
static inline void t3_rec(char src, uint32_t pin, int64_t t, uint32_t lvl) {
    uint32_t g = ++s_t3_gseq;
    uint32_t h = s_t3_head, next = (h + 1) % S06_T3_RING;
    if (next == s_t3_tail) { s_t3_ovf++; return; }
    s_t3_ring[h] = (t3_ev_t){ .t_us = t, .gseq = g, .run = s_t3_run, .src = src, .gpio = (uint8_t)pin,
                              .lvl = (uint8_t)lvl };
    s_t3_head = next;
}

static void t3_isr_mark(void *arg) {
    int64_t t = esp_timer_get_time();
    taskENTER_CRITICAL_ISR(&s_t3_mux);
    if (s_tx_ready)                              // như sự kiện IMU: chưa có socket thì không ghi
        t3_rec('M', S06_T3_PIN_MARK, t, gpio_ll_get_level(&GPIO, S06_T3_PIN_MARK));
    taskEXIT_CRITICAL_ISR(&s_t3_mux);
}

// D lấy giờ trước khóa, rồi chờ s_t3_mux, ghi bản ghi và mở 8 chân encoder: cạnh encoder giữa lúc PF3 đổi và lúc
// mở xong chân không được ghi (vùng mù của (ii) = trễ ISR + chờ khóa + ghi + mở chân; phần sau chưa đo; T3C-R2-3).
static void t3_isr_dbg(void *arg) {
    int64_t t = esp_timer_get_time();
    taskENTER_CRITICAL_ISR(&s_t3_mux);
    if (!s_t3_on) {
        t3_pin_off(S06_T3_PIN_DBG);
    } else {
        t3_rec('D', S06_T3_PIN_DBG, t, gpio_ll_get_level(&GPIO, S06_T3_PIN_DBG));
        s_t3_enc_deadline = t + S06_T3_ENC_WIN_US;
        for (int i = 0; i < 8; i++) t3_pin_on(T3_ENC_PINS[i]);
    }
    taskEXIT_CRITICAL_ISR(&s_t3_mux);
}

// T3C-3 (DEFERRED, P3): bộ phân phối ISR giữ bản sao trạng thái; một chân còn mở từ cửa sổ trước mà có cạnh
// đúng trước D có thể được gọi sau D với giờ mới. Lịch T3 giữ mọi bánh ≥ 2 rad/s (cạnh mỗi kênh ≤ 4,76 ms) và
// bậc cách ≥ 50 ms, nên mọi chân đã tự đóng ở cạnh đầu sau hạn 11 ms trước bậc kế; lượt khác lịch T3 không có
// bảo đảm này.
static void t3_isr_enc(void *arg) {
    int64_t t = esp_timer_get_time();
    uint32_t pin = (uint32_t)(uintptr_t)arg;
    taskENTER_CRITICAL_ISR(&s_t3_mux);
    t3_pin_off(pin);                             // mỗi lần mở chỉ ghi cạnh đầu tiên của chân này
    if (s_t3_on && t <= s_t3_enc_deadline)
        t3_rec('N', pin, t, gpio_ll_get_level(&GPIO, pin));
    taskEXIT_CRITICAL_ISR(&s_t3_mux);
}

static void t3_isr_loop(void *arg) {
    int64_t t = esp_timer_get_time();
    taskENTER_CRITICAL_ISR(&s_t3_mux);
    if (!s_t3_loop_on) t3_pin_off(S06_T3_PIN_LOOP_I);
    else t3_rec('L', S06_T3_PIN_LOOP_I, t, gpio_ll_get_level(&GPIO, S06_T3_PIN_LOOP_I));
    taskEXIT_CRITICAL_ISR(&s_t3_mux);
}

static void t3_loop_cb(void *arg) {
    // Ghi mốc O và đảo chân trong vùng khóa (tắt ngắt ở lõi này, giữ s_t3_mux): ISR L (lõi nào cũng vậy) chỉ
    // ghi sau khi mốc O đã vào vòng đệm, và không có ngắt chen giữa lấy giờ và ghi chân (L − O = ghi chân + trễ
    // ngắt tới lúc ISR L lấy giờ; ISR L lấy giờ TRƯỚC khóa, nên L − O không gồm thời gian chờ khóa: T3C-R2-3).
    taskENTER_CRITICAL(&s_t3_mux);
    if (s_t3_loop_on) {
        uint32_t lvl = s_t3_loop_lvl ^ 1u;
        s_t3_loop_lvl = lvl;
        int64_t t = esp_timer_get_time();
        t3_rec('O', S06_T3_PIN_LOOP_O, t, lvl);
        gpio_ll_set_level(&GPIO, S06_T3_PIN_LOOP_O, lvl);
    }
    taskEXIT_CRITICAL(&s_t3_mux);
}

// Đầu/cuối lượt (gọi trong start_run/end_run, task control_task). run = lượt mới (0 ở cuối lượt);
// t3 = lượt hồ sơ t3 (bật ngắt D; D mở N); loop = cặp O → L (lượt t3 và heavy: Liam 17/11 "Bật cả trong heavy",
// hiệu chuẩn trễ ISR khi đủ tải, spec mục 4.1). Trong s_t3_mux: run, cờ và gseq đổi cùng lúc, nên mọi bản ghi
// có gseq trong (t3_g0; t3_g1] mang run của lượt này (T3C-11, #run_stats).
static void t3_set(uint16_t run, bool t3, bool loop) {
    taskENTER_CRITICAL(&s_t3_mux);
    if (run) {
        s_t3_enc_deadline = 0;
        s_t3_g0 = s_t3_gseq;
        s_t3_run = run;
        s_t3_on = t3;
        s_t3_loop_on = loop;
        if (t3) t3_pin_on(S06_T3_PIN_DBG);
        if (loop) t3_pin_on(S06_T3_PIN_LOOP_I);
    } else {
        s_t3_on = false;
        s_t3_loop_on = false;
        t3_pin_off(S06_T3_PIN_DBG);
        t3_pin_off(S06_T3_PIN_LOOP_I);
        for (int i = 0; i < 8; i++) t3_pin_off(T3_ENC_PINS[i]);
        s_t3_g1 = s_t3_gseq;
        s_t3_run = 0;
    }
    taskEXIT_CRITICAL(&s_t3_mux);
}

static void t3_init(void) {
    // Chân vào: kéo xuống (chân chưa nối không sinh cạnh giả); chân ra GPIO39 bắt đầu ở 0
    gpio_config_t in = { .pin_bit_mask = (1ULL << S06_T3_PIN_MARK) | (1ULL << S06_T3_PIN_DBG) |
                                         (1ULL << S06_T3_PIN_LOOP_I),
                         .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_DISABLE,
                         .pull_down_en = GPIO_PULLDOWN_ENABLE, .intr_type = GPIO_INTR_DISABLE };
    ESP_ERROR_CHECK(gpio_config(&in));
    gpio_config_t out = { .pin_bit_mask = 1ULL << S06_T3_PIN_LOOP_O, .mode = GPIO_MODE_OUTPUT,
                          .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE,
                          .intr_type = GPIO_INTR_DISABLE };
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(S06_T3_PIN_LOOP_O, 0);
    // Dịch vụ ISR GPIO: thư viện BNO08x đã cài trong imu_init (cờ 0, trong task không ghim lõi) cho chân HINT,
    // nên ở đây thường trả ESP_ERR_INVALID_STATE; các ISR T3 dùng chung ngắt đó với HINT (lõi chưa biết: T3C-1)
    esp_err_t rc = gpio_install_isr_service(0);
    if (rc != ESP_OK && rc != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(rc);
    // Chân encoder: không gọi gpio_config (giữ cấu hình vào của PCNT), chỉ đặt kiểu ngắt mọi cạnh.
    // gpio_isr_handler_add tự bật ngắt nên tắt ngay; ISR lỡ chạy trước đó thấy cờ tắt và tự tắt chân.
    for (int i = 0; i < 8; i++) {
        ESP_ERROR_CHECK(gpio_set_intr_type(T3_ENC_PINS[i], GPIO_INTR_ANYEDGE));
        ESP_ERROR_CHECK(gpio_isr_handler_add(T3_ENC_PINS[i], t3_isr_enc, (void *)(uintptr_t)T3_ENC_PINS[i]));
        t3_pin_off(T3_ENC_PINS[i]);
    }
    ESP_ERROR_CHECK(gpio_set_intr_type(S06_T3_PIN_DBG, GPIO_INTR_ANYEDGE));
    ESP_ERROR_CHECK(gpio_isr_handler_add(S06_T3_PIN_DBG, t3_isr_dbg, NULL));
    t3_pin_off(S06_T3_PIN_DBG);
    ESP_ERROR_CHECK(gpio_set_intr_type(S06_T3_PIN_LOOP_I, GPIO_INTR_ANYEDGE));
    ESP_ERROR_CHECK(gpio_isr_handler_add(S06_T3_PIN_LOOP_I, t3_isr_loop, NULL));
    t3_pin_off(S06_T3_PIN_LOOP_I);
    ESP_ERROR_CHECK(gpio_set_intr_type(S06_T3_PIN_MARK, GPIO_INTR_POSEDGE));
    ESP_ERROR_CHECK(gpio_isr_handler_add(S06_T3_PIN_MARK, t3_isr_mark, NULL));   // bật thường trực

    const esp_timer_create_args_t la = { .callback = t3_loop_cb, .name = "s06_t3loop",
                                         .dispatch_method = ESP_TIMER_TASK };
    esp_timer_handle_t lh;
    ESP_ERROR_CHECK(esp_timer_create(&la, &lh));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lh, S06_T3_LOOP_US));
}

// ─── Trạng thái lượt ─────────────────────────────────────────────────────────
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_run_active;
static uint16_t s_run_id;              // số thứ tự lượt, tăng ở start_run (trong s_mux); 0 = chưa có lượt
static int64_t  s_t_start, s_dur_us;
static int      s_profile;
static bool     s_auto_end;
// Lệnh chờ control_task xử lý (cmd_task ghi, s06_tick đọc, trong s_mux)
static bool     s_req_start, s_req_stop;
static int      s_req_profile;
static int64_t  s_req_dur_us;
static bool     s_req_auto_end;
static char     s_req_reason[24];
static bool     s_force_apply;
static int      s_last_speed[4];
// Hở gyro lớn nhất trong lượt, trên chuỗi liên tục [L7-14] (hook IMU ghi, reset khi bắt đầu lượt)
static volatile bool    s_gap_reset;
static volatile int64_t s_gyro_last_t, s_gyro_gap_max;
// Bộ đếm lúc bắt đầu lượt, để #run_end báo số tăng trong lượt
static uint32_t s_run0_ev_qdrop, s_run0_enc_ovf, s_run0_log_qdrop, s_run0_t3_ovf;
// log_send_err tại START: #run_end báo log_send_err_run (Codex Sol vòng 1/2 S37: mốc lấy từ DATA đầu
// tiên PC nhận được có thể muộn hơn START, làm thiếu lỗi gửi đầu lượt)
static uint32_t s_run0_log_send_err;
static imu_drops_t s_run0_imu;

// ─── Đẩy sự kiện ─────────────────────────────────────────────────────────────
static void push(const s06_ev_t *e) {
    if (!s_q || xQueueSend(s_q, e, 0) != pdTRUE) s_ev_qdrop = s_ev_qdrop + 1;
}

static void push_text(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void push_text(const char *fmt, ...) {
    s06_ev_t e = { .kind = EV_TEXT };
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(e.u.text, sizeof e.u.text, fmt, ap);
    va_end(ap);
    push(&e);
}

static void imu_hook(const imu_event_t *ie) {
    if (!s_tx_ready) return;
    if (ie->kind == IMU_RPT_GYRO && ie->stage == IMU_STAGE_CB) {
        if (s_gap_reset) { s_gap_reset = false; s_gyro_last_t = 0; s_gyro_gap_max = 0; }
        if (s_gyro_last_t && ie->t_us - s_gyro_last_t > s_gyro_gap_max)
            s_gyro_gap_max = ie->t_us - s_gyro_last_t;
        s_gyro_last_t = ie->t_us;
    }
    s06_ev_t e = { .kind = EV_IMU };
    e.u.imu = *ie;
    push(&e);
}

// Đọc count 1 kHz trong ISR GPTimer ở lõi 1 (S06 03/12, Liam "Theo khuyến nghị cả 3 câu": giữ ngưỡng C1-13 ≤ 2 ms,
// sửa firmware). Trước đây là callback esp_timer (task esp_timer, lõi 0): lượt T3b run07b 02/12 khoảng lớn nhất
// giữa hai lần đọc 2354 µs; nghi do lõi 0 gần bão hòa trong lượt heavy (run00_thu4: lõi 0 rảnh 0,5 %). ISR chạy
// trước mọi task của lõi 1; chỉ vùng khóa có tắt ngắt (taskENTER_CRITICAL ở lõi 1) làm trễ được nó.
// pcnt_unit_get_count, esp_timer_get_time gọi được trong ISR (pulse_cnt.h, IDF 5.5).
static bool enc_timer_cb(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev, void *arg) {
    // S41: kiểm lượt và đếm cùng một vùng khóa với end_run, để mọi lần đọc đã đếm đều thuộc lượt
    taskENTER_CRITICAL_ISR(&s_mux);
    bool active = s_run_active;
    uint16_t run = s_run_id;
    if (active) s_enc_reads++;
    taskEXIT_CRITICAL_ISR(&s_mux);
    if (!active) return false;
    enc_rd_t r;
    r.run = run;                       // manifest lượt (S58): dòng E mang lượt đã đếm lần đọc này
    int32_t c[ENC_COUNT];
    r.t_b = esp_timer_get_time();
    encoder_read_all(c);
    r.dur = (int32_t)(esp_timer_get_time() - r.t_b);
    for (int i = 0; i < 4; i++) r.c[i] = c[i];
    uint32_t h = s_ring_head, next = (h + 1) % S06_ENC_RING;
    if (next == s_ring_tail) { s_enc_ovf = s_enc_ovf + 1; return false; }
    s_ring[h] = r;
    s_ring_head = next;
    return false;
}

// Ngắt được cài trên lõi gọi gptimer_register_event_callbacks/gptimer_enable (esp_intr_alloc), nên dựng timer
// trong một task ghim lõi 1 rồi xóa task.
static void enc_timer_setup_task(void *arg) {
    gptimer_handle_t t = NULL;
    const gptimer_config_t cfg = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP,
                                   .resolution_hz = 1000000 };
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &t));
    const gptimer_event_callbacks_t cbs = { .on_alarm = enc_timer_cb };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(t, &cbs, NULL));
    const gptimer_alarm_config_t al = { .alarm_count = S06_ENC_PERIOD_US, .reload_count = 0,
                                        .flags.auto_reload_on_alarm = true };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(t, &al));
    ESP_ERROR_CHECK(gptimer_enable(t));
    ESP_ERROR_CHECK(gptimer_start(t));
    ESP_LOGI(TAG, "enc gptimer %d us on core %d", S06_ENC_PERIOD_US, xPortGetCoreID());
    vTaskDelete(NULL);
}

// ─── Gửi UDP (gom nhiều dòng một gói) ────────────────────────────────────────
static int                s_sock = -1;
static struct sockaddr_in s_dest;
static char               s_pkt[1400];
static int                s_pkt_len;
static uint32_t           s_qseq, s_eseq;

// ─── Đường log UART0 → Pi (CH343), xem s06_load.h ─────────────────────────────
#define S06_UART_NUM             UART_NUM_0
#define S06_UART_BAUD            2000000        // ~200 kB/s; log heavy ~125 kB/s cả tiền tố (thu4: 120 kB/s văn bản)
// 8 KB (~65 ms log heavy): bản đầu 32 KB thì bật UART không thành (lượt thử 02/12 run00_thu6: luồng vẫn đi UDP;
// nghi thiếu RAM trong khi WiFi chạy); đầy thì uart_write_bytes chờ, hàng đợi sự kiện / vòng E (1 s) đỡ
#define S06_UART_TXBUF           (8 * 1024)
#define S06_UART_START_DELAY_MS  3000           // sau WiFi nối: dòng khởi động (#fw 115200) đã ra hết
static SemaphoreHandle_t s_uart_mux;
static volatile bool     s_uart_ok;
static char              s_ustage[2048];        // dòng dài nhất: tiêu đề CSV logger ~1,1 kB; gói sự kiện 1 400 B

static void s06_uart_start(void) {
    // Lỗi thì giữ đường UDP và báo một dòng #uart_fail (đi UDP) để Pi thấy, không lặng lẽ
    const char *step = "mutex";
    esp_err_t err = ESP_OK;
    s_uart_mux = xSemaphoreCreateMutex();
    if (s_uart_mux) {
        step = "install";
        if (!uart_is_driver_installed(S06_UART_NUM))
            err = uart_driver_install(S06_UART_NUM, 256, S06_UART_TXBUF, 0, NULL, 0);
        if (err == ESP_OK) {
            step = "config";
            const uart_config_t c = { .baud_rate = S06_UART_BAUD, .data_bits = UART_DATA_8_BITS,
                                      .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
                                      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT };
            fflush(stdout);
            err = uart_param_config(S06_UART_NUM, &c);
        }
    }
    if (!s_uart_mux || err != ESP_OK) {
        push_text("uart_fail,step=%s,err=%d,free_int=%u", step, (int)err,
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        return;
    }
    esp_log_level_set("*", ESP_LOG_NONE);     // UART0 là console: tắt ESP_LOG; printf còn lại Pi bỏ qua (không tiền tố)
    uart_vfs_dev_use_driver(S06_UART_NUM);    // printf đi qua cùng driver (khóa mỗi lần ghi): không chen giữa gói
    s_uart_ok = true;
    push_text("uart_ok,baud=%d,txbuf=%d", S06_UART_BAUD, S06_UART_TXBUF);   // dòng đầu của luồng UART
}

bool s06_uart_ready(void) { return s_uart_ok; }

int s06_uart_send(char ch, const char *buf, int n) {
    if (!s_uart_ok || !buf || n <= 0) return -1;
    int rc = 0, k = 0;
    xSemaphoreTake(s_uart_mux, portMAX_DELAY);
    for (int i = 0; i < n; ) {
        const char *nl = memchr(buf + i, '\n', (size_t)(n - i));
        int len = nl ? (int)(nl - (buf + i)) + 1 : n - i;
        if (k + 3 + len + 1 > (int)sizeof s_ustage) {
            if (k && uart_write_bytes(S06_UART_NUM, s_ustage, k) != k) rc = -1;
            k = 0;
            if (3 + len + 1 > (int)sizeof s_ustage) { rc = -1; i += len; continue; }   // dòng quá dài: bỏ, có đếm
        }
        s_ustage[k++] = '@';
        s_ustage[k++] = ch;
        s_ustage[k++] = ',';
        memcpy(s_ustage + k, buf + i, (size_t)len);
        k += len;
        if (!nl) s_ustage[k++] = '\n';
        i += len;
    }
    if (k && uart_write_bytes(S06_UART_NUM, s_ustage, k) != k) rc = -1;
    xSemaphoreGive(s_uart_mux);
    return rc;
}

static void flush_pkt(void) {
    if (s_pkt_len == 0) return;
    int bad = s_uart_ok ? s06_uart_send('V', s_pkt, s_pkt_len) < 0
                        : sendto(s_sock, s_pkt, s_pkt_len, 0, (struct sockaddr *)&s_dest, sizeof s_dest) < 0;
    if (bad) s_ev_send_err = s_ev_send_err + 1;
    s_pkt_len = 0;
}

static void append(const char *line, int n) {
    if (n <= 0) return;
    if (n > (int)sizeof s_pkt) n = sizeof s_pkt;
    if (s_pkt_len + n > (int)sizeof s_pkt) flush_pkt();
    memcpy(s_pkt + s_pkt_len, line, n);
    s_pkt_len += n;
}

static void format_ev(const s06_ev_t *e) {
    char l[300];
    int n = 0;
    uint32_t q = ++s_qseq;
    if (e->kind == EV_IMU) {
        const imu_event_t *i = &e->u.imu;
        if (i->kind == IMU_EVT_RESET)
            n = snprintf(l, sizeof l, "R,%lu,%lld,%lu\n", (unsigned long)q, (long long)i->t_us,
                         (unsigned long)i->n);
        else if (i->stage == IMU_STAGE_RX)
            n = snprintf(l, sizeof l, "J,%lu,%lld,%u,%u,%u,%lu\n", (unsigned long)q, (long long)i->t_us,
                         i->kind, i->applied, i->seq, (unsigned long)i->epoch);
        else
            n = snprintf(l, sizeof l, "I,%lu,%lld,%u,%u,%u,%lu,%lu,%lu,%.9g,%.9g,%.9g\n",
                         (unsigned long)q, (long long)i->t_us, i->kind, i->applied, i->seq,
                         (unsigned long)i->epoch, (unsigned long)i->n, (unsigned long)i->lib_n,
                         (double)i->v[0], (double)i->v[1], (double)i->v[2]);
    } else if (e->kind == EV_PWM) {
        const motor_set_info_t *m = &e->u.pwm.m;
        n = snprintf(l, sizeof l, "P,%lu,%lld,%lld,%u,%d,%d,%lu,%d,%lu,%u\n", (unsigned long)q,
                     (long long)m->t_before, (long long)m->t_after, e->u.pwm.wheel, e->u.pwm.speed,
                     m->gpio[0], (unsigned long)m->cmp[0], m->gpio[1], (unsigned long)m->cmp[1],
                     (unsigned)e->u.pwm.run);
    } else {
        n = snprintf(l, sizeof l, "#%s,qseq=%lu\n", e->u.text, (unsigned long)q);
    }
    if (n >= (int)sizeof l) n = sizeof l - 1;
    append(l, n);
}

static void format_stat(int64_t t_now) {
    imu_drops_t d;
    imu_get_drops(&d);
    uint32_t ok = 0, bad = 0;
    int64_t last = 0;
    traj_receiver_stats(&ok, &bad, &last);
    float temp_c = NAN;
    if (!s_tsens || temperature_sensor_get_celsius(s_tsens, &temp_c) != ESP_OK) temp_c = NAN;
    char l[240];
    int n = snprintf(l, sizeof l, "S,%lu,%lld,%d,%lu,%lu,%lu,%lu,%lu,%lld,%lu,%lu,%lu,%lu,%lu,%.1f\n",
                     (unsigned long)++s_qseq, (long long)t_now, (int)s_run_active,
                     (unsigned long)s_ev_qdrop, (unsigned long)s_enc_ovf,
                     (unsigned long)d.rx_queue, (unsigned long)d.cb_queue, (unsigned long)d.cb_mutex,
                     (long long)s_gyro_gap_max, (unsigned long)ok, (unsigned long)bad,
                     (unsigned long)logger_qdrop(), (unsigned long)logger_send_err(),
                     (unsigned long)s_ev_send_err, (double)temp_c);
    append(l, n < (int)sizeof l ? n : (int)sizeof l - 1);
}

// ─── CPU mỗi 1 s (Liam 15/11, CODE_S06 "Bỏ tải + đo CPU"; Codex vòng 1 AGVS06-2..8, "Sửa 6 mục + vòng 2") ──
// Dòng văn bản "#cpu,run=..,win_us=..,IDLE0=..,IDLE1=..,<task>=..,..,cut=..,qseq=" sau dòng S; mỗi số là phần
// nghìn của một lõi trong cửa sổ từ lần đọc trước.
// - win_us: hiệu portGET_RUN_TIME_COUNTER_VALUE() (esp_timer 1 µs) giữa hai lần đọc, cùng đồng hồ với bộ đếm task.
// - IDLE0/IDLE1: ulTaskGetIdleRunTimeCounterForCore (không quét stack, không đọc TCB task khác); luôn in đầu dòng.
// - Task khác: danh sách tên cố định S06_CPU_NAMES (tên lưu tối đa 15 byte), handle lấy MỘT lần ở lần đọc đầu
//   (xTaskGetHandle), lần đọc đầu chỉ làm khi đã có lượt (s_run_id > 0: app_main đã tạo xong mọi task); mỗi lần đọc
//   vTaskGetInfo(.., pdFALSE, ..): không quét stack. nf = số tên không tìm thấy lúc đó (không bao giờ in).
//   sum = IDLE0 + IDLE1 + mọi task có handle (kể cả bị cut), phần nghìn của một lõi (hai lõi = 2000): phần thiếu
//   là task ngoài danh sách, sai lệch cửa sổ, và làm tròn xuống từng mục (tới 1 ‰ mỗi mục). Thời gian ISR KHÔNG
//   tách ra được: kernel cộng nó vào task bị ngắt, kể cả IDLE (Codex vòng 3 AGVS06-R3-1).
//   Giới hạn (Codex vòng 2 AGVS06-3, -4): logger, traj_wifi, gain_rx, s06_cmd tự xóa khi socket/bind lỗi, không
//   đồng bộ với lần đọc đầu, và xTaskGetHandle còn thấy task đã xóa đang chờ thu hồi; khi đó handle có thể trỏ vào
//   TCB đã giải phóng. Lượt có dòng lỗi socket/bind của các task đó ở serial thì không dùng dòng #cpu.
//   (kernel không-SMP IDF 5.5 không có ulTaskGetRunTimeCounter để đọc an toàn hơn).
// - Bộ đếm 32 bit: hiệu không dấu đúng khi một lần tràn; kernel bỏ lát chạy băng qua chỗ tràn (mỗi ~71,6 phút
//   uptime, AGVS06-6), lượt dài nhất 610 s. Bộ đếm cộng tới lần đổi task gần nhất, task đang chạy lúc đọc bị tính
//   phần đó sang cửa sổ sau (AGVS06-7).
// - cut: số task trong danh sách không in vì dòng đầy (AGVS06-8); sum vẫn cộng cả chúng.
// Chỉ khi sdkconfig.s06_load bật CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS.
#if (configGENERATE_RUN_TIME_STATS == 1) && (configUSE_TRACE_FACILITY == 1)
static const char *const S06_CPU_NAMES[] = {
    "wifi", "tiT", "esp_timer", "logger", "s06_tx", "s06_cmd", "ibus", "traj", "traj_uart", "traj_wifi",
    "led", "gain_rx", "bno08x_cb_task", "bno08x_data_pro", "bno08x_sh2_HAL_", "encoder", "control",
    "sys_evt", "ipc0", "ipc1",
};
#define S06_CPU_N (int)(sizeof S06_CPU_NAMES / sizeof S06_CPU_NAMES[0])
static TaskHandle_t                s_cpu_h[S06_CPU_N];
static configRUN_TIME_COUNTER_TYPE s_cpu_prev[S06_CPU_N], s_cpu_idle_prev[2], s_cpu_t_prev;
static bool                        s_cpu_init;

static void format_cpu(int64_t t_now) {
    (void)t_now;
    if (!s_cpu_init && s_run_id == 0) return;              // baseline only once a run exists (every task created)
    configRUN_TIME_COUNTER_TYPE now = portGET_RUN_TIME_COUNTER_VALUE();
    configRUN_TIME_COUNTER_TYPE idle[2] = { ulTaskGetIdleRunTimeCounterForCore(0),
                                            ulTaskGetIdleRunTimeCounterForCore(1) };
    configRUN_TIME_COUNTER_TYPE cnt[S06_CPU_N];
    for (int k = 0; k < S06_CPU_N; k++) {
        if (!s_cpu_init) s_cpu_h[k] = xTaskGetHandle(S06_CPU_NAMES[k]);
        cnt[k] = 0;
        if (s_cpu_h[k]) {
            TaskStatus_t st;
            vTaskGetInfo(s_cpu_h[k], &st, pdFALSE, eInvalid);
            cnt[k] = st.ulRunTimeCounter;
        }
    }
    bool first = !s_cpu_init;
    configRUN_TIME_COUNTER_TYPE win = now - s_cpu_t_prev;
    configRUN_TIME_COUNTER_TYPE d_idle[2] = { idle[0] - s_cpu_idle_prev[0], idle[1] - s_cpu_idle_prev[1] };
    configRUN_TIME_COUNTER_TYPE d[S06_CPU_N];
    for (int k = 0; k < S06_CPU_N; k++) { d[k] = cnt[k] - s_cpu_prev[k]; s_cpu_prev[k] = cnt[k]; }
    s_cpu_t_prev = now;
    s_cpu_idle_prev[0] = idle[0];
    s_cpu_idle_prev[1] = idle[1];
    s_cpu_init = true;
    if (first || win == 0) return;                         // first call: baseline only
    char t[256];
    int len = snprintf(t, sizeof t, "cpu,run=%u,win_us=%lu,IDLE0=%lu,IDLE1=%lu", (unsigned)s_run_id,
                       (unsigned long)win, (unsigned long)((uint64_t)d_idle[0] * 1000u / win),
                       (unsigned long)((uint64_t)d_idle[1] * 1000u / win));
    bool used[S06_CPU_N] = { false };
    int cut = 0, nf = 0;
    uint64_t sum = (uint64_t)d_idle[0] * 1000u / win + (uint64_t)d_idle[1] * 1000u / win;
    for (int k = 0; k < S06_CPU_N; k++) if (!s_cpu_h[k]) nf++;
    for (int r = 0; r < S06_CPU_N; r++) {
        int best = -1;
        for (int k = 0; k < S06_CPU_N; k++)
            if (!used[k] && s_cpu_h[k] && (best < 0 || d[k] > d[best])) best = k;
        if (best < 0) break;
        used[best] = true;
        BaseType_t c = xTaskGetCoreID(s_cpu_h[best]);
        char item[40];
        uint64_t pm = (uint64_t)d[best] * 1000u / win;
        sum += pm;
        int n = snprintf(item, sizeof item, ",%s@%c=%lu", S06_CPU_NAMES[best], c == 0 ? '0' : (c == 1 ? '1' : 'x'),
                         (unsigned long)pm);
        if (len + n >= (int)sizeof t - 40) { cut++; continue; }
        memcpy(t + len, item, n + 1);
        len += n;
    }
    snprintf(t + len, sizeof t - len, ",sum=%lu,nf=%d,cut=%d", (unsigned long)sum, nf, cut);
    char l[300];
    int m = snprintf(l, sizeof l, "#%s,qseq=%lu\n", t, (unsigned long)++s_qseq);
    append(l, m < (int)sizeof l ? m : (int)sizeof l - 1);
}
#else
static void format_cpu(int64_t t_now) { (void)t_now; }
#endif

static void tx_task(void *pv) {
    while (!wifi_is_connected()) vTaskDelay(pdMS_TO_TICKS(200));
    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_sock < 0) {
        ESP_LOGE(TAG, "event socket failed");
        vTaskDelete(NULL);
        return;
    }
    fcntl(s_sock, F_SETFL, fcntl(s_sock, F_GETFL, 0) | O_NONBLOCK);
    s_dest.sin_family = AF_INET;
    s_dest.sin_port   = htons(S06_EVT_PORT);
    inet_pton(AF_INET, S06_DEST_IP, &s_dest.sin_addr);
    ESP_LOGI(TAG, "events -> UART0 %d baud (after %d ms), commands on udp %d", S06_UART_BAUD,
             S06_UART_START_DELAY_MS, S06_CMD_PORT);
    vTaskDelay(pdMS_TO_TICKS(S06_UART_START_DELAY_MS));
    s06_uart_start();
    s_tx_ready = true;

    int64_t t_stat = esp_timer_get_time() + S06_STAT_US;
    s06_ev_t e;
    // Chờ ít nhất 1 tick (S06 buổi thử 15/11, CODE_S06; Liam "Sửa 1 dòng, nạp lại, chạy tiếp"):
    // tick 100 Hz (sdkconfig.s06_load) nên pdMS_TO_TICKS(2) = 0, task không bao giờ chờ, quay vòng
    // chiếm CPU 0 (task_wdt: IDLE0, "CPU 0: s06_tx"), logger_task (ưu tiên 1) không chạy, log 100 Hz
    // mất gần hết (05_DATA/results/S06/2026-11-15_run01_thu/T6). 1 tick = 10 ms: vòng đệm E (1 s) vẫn đủ.
    // Giới hạn (Codex vòng 1 AGVS06-1, DEFERRED): hàng đợi không bao giờ rỗng (sinh sự kiện ≥ tốc độ xả, tức CPU
    // đã bão hòa) thì task không chờ; nguồn sự kiện có tốc độ chặn trên (IMU 300/s, E 1 kHz, P, lệnh UDP).
    const TickType_t wait = pdMS_TO_TICKS(2) > 0 ? pdMS_TO_TICKS(2) : 1;
    while (1) {
        if (xQueueReceive(s_q, &e, wait) == pdTRUE) {
            format_ev(&e);
            while (xQueueReceive(s_q, &e, 0) == pdTRUE) format_ev(&e);
        }
        while (s_ring_tail != s_ring_head) {
            const enc_rd_t *r = &s_ring[s_ring_tail];
            char l[120];
            int n = snprintf(l, sizeof l, "E,%lu,%lld,%lld,%ld,%ld,%ld,%ld,%u\n", (unsigned long)++s_eseq,
                             (long long)r->t_b, (long long)(r->t_b + r->dur),
                             (long)r->c[0], (long)r->c[1], (long)r->c[2], (long)r->c[3], (unsigned)r->run);
            s_ring_tail = (s_ring_tail + 1) % S06_ENC_RING;
            append(l, n);
        }
        while (s_t3_tail != s_t3_head) {
            const t3_ev_t *g = &s_t3_ring[s_t3_tail];
            char l[96];
            int n = snprintf(l, sizeof l, "T3,%lu,%lld,%c,%u,%u,%lu,%u\n", (unsigned long)++s_qseq,
                             (long long)g->t_us, g->src, (unsigned)g->gpio, (unsigned)g->lvl,
                             (unsigned long)g->gseq, (unsigned)g->run);
            s_t3_tail = (s_t3_tail + 1) % S06_T3_RING;
            append(l, n);
        }
        int64_t now = esp_timer_get_time();
        if (now >= t_stat) {
            format_stat(now);
            format_cpu(now);
            t_stat += S06_STAT_US;
        }
        flush_pkt();
    }
}

// ─── Lệnh UDP từ Pi (Q-S2): "START <zero|heavy|t6> <thời lượng s> <tự kết thúc 0|1>", "STOP <lý do>" ─
static int profile_id(const char *s) {
    for (int i = 0; i < (int)(sizeof PROF_NAME / sizeof PROF_NAME[0]); i++)
        if (strcmp(s, PROF_NAME[i]) == 0) return i;
    return -1;
}

static void cmd_task(void *pv) {
    while (!wifi_is_connected()) vTaskDelay(pdMS_TO_TICKS(200));
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(S06_CMD_PORT),
                             .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (sock < 0 || bind(sock, (struct sockaddr *)&a, sizeof a) < 0) {
        ESP_LOGE(TAG, "command socket failed");
        vTaskDelete(NULL);
        return;
    }
    char buf[96];
    while (1) {
        int n = recv(sock, buf, sizeof buf - 1, 0);
        if (n <= 0) continue;
        buf[n] = '\0';
        for (int i = 0; i < n; i++)
            if (buf[i] == '\n' || buf[i] == '\r' || buf[i] == ',') buf[i] = ' ';
        char what[16] = "", prof[16] = "";
        unsigned long dur_s = 0;
        int auto_end = -1;
        const char *why = "ok";
        if (sscanf(buf, "%15s", what) != 1) {
            why = "empty";
        } else if (strcmp(what, "START") == 0) {
            int p = -1;
            if (sscanf(buf, "%*s %15s %lu %d", prof, &dur_s, &auto_end) != 3) why = "usage";
            else if ((p = profile_id(prof)) < 0) why = "profile";
            else if (dur_s == 0 || (auto_end != 0 && auto_end != 1)) why = "args";
            else {
                taskENTER_CRITICAL(&s_mux);
                if (s_run_active || s_req_start) why = "busy";
                else {
                    s_req_start    = true;
                    s_req_profile  = p;
                    s_req_dur_us   = (int64_t)dur_s * 1000000LL;
                    s_req_auto_end = auto_end;
                }
                taskEXIT_CRITICAL(&s_mux);
            }
        } else if (strcmp(what, "STOP") == 0) {
            char reason[24] = "stop_cmd";
            sscanf(buf, "%*s %23s", reason);
            taskENTER_CRITICAL(&s_mux);
            if (!s_run_active) why = "idle";
            else {
                s_req_stop = true;
                memcpy(s_req_reason, reason, sizeof s_req_reason);
            }
            taskEXIT_CRITICAL(&s_mux);
        } else {
            why = "unknown";
        }
        push_text("ack,t_us=%lld,ok=%d,why=%s,cmd=%.60s", (long long)esp_timer_get_time(),
                  strcmp(why, "ok") == 0, why, buf);
    }
}

// ─── Cấu hình, hash (Z21, L7-23) ─────────────────────────────────────────────
static uint32_t fnv1a(const char *s) {
    uint32_t h = 2166136261u;
    while (*s) { h ^= (uint8_t)*s++; h *= 16777619u; }
    return h;
}

static void start_run(int64_t t_now, int prof, int64_t dur_us, bool auto_end) {
    // Cấu hình lượt (dòng #cfg) và hash trên cấu hình + bản build (dòng #run_start)
    char cfg[128], all[224];
    snprintf(cfg, sizeof cfg, "profile=%s;duration_us=%lld;auto_end=%d;imu_period_us=%lu;"
             "enc_period_us=%d;heavy_swap_us=%lld;t6_hold_us=%lld",
             PROF_NAME[prof], (long long)dur_us, auto_end, (unsigned long)IMU_REPORT_PERIOD_US,
             S06_ENC_PERIOD_US, S06_HEAVY_SWAP_US, S06_T6_HOLD_US);
    snprintf(all, sizeof all, "%s;fw=%s;dirty=%d;env=%s", cfg, FW_GIT_SHA, FW_GIT_DIRTY, FW_ENV);
    s_run0_ev_qdrop  = s_ev_qdrop;
    s_run0_enc_ovf   = s_enc_ovf;
    s_run0_t3_ovf    = s_t3_ovf;
    s_run0_log_qdrop = logger_qdrop();
    s_run0_log_send_err = logger_send_err();
    imu_get_drops(&s_run0_imu);
    s_gap_reset  = true;
    s_profile    = prof;
    s_dur_us     = dur_us;
    s_auto_end   = auto_end;
    s_t_start    = t_now;
    s_force_apply = true;
    taskENTER_CRITICAL(&s_mux);
    s_enc_reads  = 0;
    s_run_id++;
    s_run_active = true;
    uint16_t run_new = s_run_id;
    taskEXIT_CRITICAL(&s_mux);
    t3_set(run_new, prof == PROF_T3, prof == PROF_T3 || prof == PROF_HEAVY);   // T3: M mang lượt này
    // imu_init = mã imu_init() (0 = IMU_INIT_OK), imu_init_ms = thời gian khởi tạo: spec S06 T4 (1), Liam
    // duyệt 29/10 ở phiên THESIS ("Theo khuyến nghị"), vì dòng "BNO085 init OK" chỉ ra cổng serial
    push_text("run_start,run=%u,first_data_seq=%lu,timestamp_us=%lld,profile=%s,duration_s=%lld,auto_end=%d,"
              "fw=%s,dirty=%d,env=%s,cfg_hash=%08lx,imu_init=%d,imu_init_ms=%lu",
              (unsigned)s_run_id, (unsigned long)(logger_seq() + 1), (long long)t_now, PROF_NAME[prof],
              (long long)(dur_us / 1000000LL), auto_end, FW_GIT_SHA, FW_GIT_DIRTY, FW_ENV,
              (unsigned long)fnv1a(all), imu_init_status(), (unsigned long)imu_init_ms());
    push_text("cfg,%s", cfg);
}

static void end_run(int64_t t_now, const char *reason) {
    taskENTER_CRITICAL(&s_mux);
    s_run_active = false;
    uint32_t enc_reads = s_enc_reads;
    taskEXIT_CRITICAL(&s_mux);
    t3_set(0, false, false);
    imu_drops_t d;
    imu_get_drops(&d);
    push_text("run_end,run=%u,last_data_seq=%lu,log_qdrop=%lu,log_send_err=%lu,timestamp_us=%lld,reason=%s,"
              "elapsed_us=%lld,log_qdrop_run=%lu,ev_qdrop_run=%lu,enc_ovf_run=%lu,imu_drop_run=%lu/%lu/%lu,"
              "gyro_gap_max_us=%lld",
              (unsigned)s_run_id, (unsigned long)logger_seq(), (unsigned long)logger_qdrop(),
              (unsigned long)logger_send_err(), (long long)t_now, reason,
              (long long)(t_now - s_t_start), (unsigned long)(logger_qdrop() - s_run0_log_qdrop),
              (unsigned long)(s_ev_qdrop - s_run0_ev_qdrop), (unsigned long)(s_enc_ovf - s_run0_enc_ovf),
              (unsigned long)(d.rx_queue - s_run0_imu.rx_queue),
              (unsigned long)(d.cb_queue - s_run0_imu.cb_queue),
              (unsigned long)(d.cb_mutex - s_run0_imu.cb_mutex), (long long)s_gyro_gap_max);
    // S37: own short line (#run_end is already close to the 256-character text buffer)
    // S41: enc_reads_run = số lần đọc count của lượt (dòng E Pi phải nhận = enc_reads_run − enc_ovf_run)
    // T3: t3_ovf_run = cạnh chân không vào được vòng đệm T3 trong lượt (cũng thấy ở hở gseq)
    // T3C-11: mọi bản ghi T3 của lượt có gseq trong (t3_g0; t3_g1]: Pi kiểm đủ, kể cả phần đuôi xả sau #run_end
    push_text("run_stats,run=%u,log_send_err_run=%lu,enc_reads_run=%lu,t3_ovf_run=%lu,t3_g0=%lu,t3_g1=%lu",
              (unsigned)s_run_id, (unsigned long)(logger_send_err() - s_run0_log_send_err),
              (unsigned long)enc_reads, (unsigned long)(s_t3_ovf - s_run0_t3_ovf), (unsigned long)s_t3_g0,
              (unsigned long)s_t3_g1);
}

// ─── Lịch PWM ────────────────────────────────────────────────────────────────
// T6 [ĐỀ XUẤT CODE 29/10]: mỗi mức giữ S06_T6_HOLD_US, 4 bánh cùng mức, chiều + rồi chiều −
// (một lần đổi chiều mỗi bánh), mức 0 ở mỗi chiều; một mức 4 bánh khác nhau (W15).
static const int16_t T6_STEPS[][4] = {
    {0, 0, 0, 0},
    {30, 30, 30, 30}, {50, 50, 50, 50}, {100, 100, 100, 100}, {300, 300, 300, 300},
    {330, 330, 330, 330}, {500, 500, 500, 500}, {550, 550, 550, 550}, {700, 700, 700, 700},
    {770, 770, 770, 770}, {900, 900, 900, 900}, {950, 950, 950, 950}, {970, 970, 970, 970},
    {1000, 1000, 1000, 1000},
    {100, 330, 550, 770},
    {0, 0, 0, 0},
    {-30, -30, -30, -30}, {-50, -50, -50, -50}, {-100, -100, -100, -100}, {-300, -300, -300, -300},
    {-330, -330, -330, -330}, {-500, -500, -500, -500}, {-550, -550, -550, -550},
    {-700, -700, -700, -700}, {-770, -770, -770, -770}, {-900, -900, -900, -900},
    {-950, -950, -950, -950}, {-970, -970, -970, -970}, {-1000, -1000, -1000, -1000},
    {-100, -330, -550, -770},
    {0, 0, 0, 0},
};
#define T6_N ((int)(sizeof T6_STEPS / sizeof T6_STEPS[0]))

static void schedule(int64_t t_now, int out[4]) {
    for (int i = 0; i < 4; i++) out[i] = 0;
    if (!s_run_active) return;
    int64_t t = t_now - s_t_start;
    if (s_profile == PROF_HEAVY) {
        bool swap = (t / S06_HEAVY_SWAP_US) % 2;
        out[0] = out[1] = swap ? 30 : 500;      // FL, FR
        out[2] = out[3] = swap ? 500 : 30;      // RL, RR
    } else if (s_profile == PROF_T6) {
        int64_t k = t / S06_T6_HOLD_US;
        if (k < T6_N) for (int i = 0; i < 4; i++) out[i] = T6_STEPS[k][i];
    }
}

void s06_tick(int64_t t_now, int speed_out[4]) {
    bool req_start, req_stop, req_auto;
    int req_prof;
    int64_t req_dur;
    char reason[24];
    taskENTER_CRITICAL(&s_mux);
    req_start = s_req_start;  s_req_start = false;
    req_stop  = s_req_stop;   s_req_stop  = false;
    req_prof  = s_req_profile;
    req_dur   = s_req_dur_us;
    req_auto  = s_req_auto_end;
    memcpy(reason, s_req_reason, sizeof reason);
    taskEXIT_CRITICAL(&s_mux);

    if (req_start && !s_run_active) start_run(t_now, req_prof, req_dur, req_auto);
    if (s_run_active) {
        if (req_stop) end_run(t_now, reason);
        else if (s_auto_end && t_now - s_t_start >= s_dur_us) end_run(t_now, "duration");
        if (!s_run_active) s_force_apply = true;   // về 0 và ghi lại lần ghi compare đó
    }
    schedule(t_now, speed_out);
}

void s06_apply(const int speed[4], bool force) {
    force = force || s_force_apply;
    s_force_apply = false;
    for (int i = 0; i < 4; i++) {
        if (!force && speed[i] == s_last_speed[i]) continue;
        s06_ev_t e = { .kind = EV_PWM };
        motor_set_info((motor_id_t)i, speed[i], &e.u.pwm.m);
        e.u.pwm.wheel = (uint8_t)i;
        e.u.pwm.speed = (int16_t)speed[i];
        e.u.pwm.run   = s_run_id;          // lượt mới nhất (sau #run_end: lần ép về 0 của lượt đó)
        s_last_speed[i] = speed[i];
        push(&e);
    }
}

void s06_init(void) {
    s_q = xQueueCreate(S06_QLEN, sizeof(s06_ev_t));
    configASSERT(s_q);
    esp_wifi_set_ps(WIFI_PS_NONE);   // tắt tiết kiệm điện WiFi: luồng sự kiện ~100 kB/s [ĐỀ XUẤT]
    imu_set_event_hook(imu_hook);

    // Nhiệt độ chip cho T5 (Liam 30/10); lỗi thì chỉ báo, lượt đo vẫn chạy
    temperature_sensor_config_t tc = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&tc, &s_tsens) != ESP_OK || temperature_sensor_enable(s_tsens) != ESP_OK) {
        ESP_LOGW(TAG, "temperature sensor unavailable, S lines carry nan");
        s_tsens = NULL;
    }

    xTaskCreatePinnedToCore(enc_timer_setup_task, "s06_enc_set", 3072, NULL, 3, NULL, 1);
    t3_init();

    push_text("fw,sha=%s,dirty=%d,env=%s,imu_period_us=%lu,enc_period_us=%d,dest=%s:%d,cmd_port=%d",
              FW_GIT_SHA, FW_GIT_DIRTY, FW_ENV, (unsigned long)IMU_REPORT_PERIOD_US, S06_ENC_PERIOD_US,
              S06_DEST_IP, S06_EVT_PORT, S06_CMD_PORT);
    ESP_LOGI(TAG, "#fw sha=%s dirty=%d env=%s", FW_GIT_SHA, FW_GIT_DIRTY, FW_ENV);

    // Lõi 1 (buổi thử 02/12 run00_thu4: lõi 0 rảnh trung bình 0,5 % trong lượt heavy, lõi 1 rảnh ~77 %);
    // ưu tiên 2 dưới control (5) và encoder (6) của lõi 1. cmd_task giữ lõi 0 (nhận UDP).
    xTaskCreatePinnedToCore(tx_task,  "s06_tx",  6144, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(cmd_task, "s06_cmd", 4096, NULL, 2, NULL, 0);
}

#endif // S06_LOAD
