#ifndef WHEEL_CTRL_H
#define WHEEL_CTRL_H

#include <stdbool.h>

// ─────────────────────────────────────────
// Vòng tốc độ bánh (THỬ KHẢ THI, nhánh feat/wheel-loop-thu, 20/11/2026; chưa nạp board nào).
//
// Firmware 5bde4c5: vòng thân (vx, vy, wz) → động học ngược → PWM, không có vòng tốc độ từng
// bánh. Bốn bánh, ba bậc tự do thân: tổ hợp n = (FL + FR − RL − RR)/4 của tốc độ bánh không ứng
// với chuyển động nào của thân cứng và không vòng nào điều khiển nó (báo cáo CODE_XETHAT
// 03_CODE/docs/2026-11-21_Phan_tich_xe_that_yaw_IMU_truot_cheo_v1.md mục 3).
//
// Khối này nằm giữa động học ngược và PWM (vel_ctrl.c bước 10), chỉ biên dịch vào vel_ctrl.c khi
// build có -DWHEEL_LOOP=1 hoặc 2 (mặc định 0: mã y như 5bde4c5):
//   WHEEL_LOOP_PI4  (1)  PI từng bánh: u_i = w_ref,i + kp·e_i + ∫ki·e_i,  e_i = w_ref,i − w_i
//   WHEEL_LOOP_NULL (2)  chỉ PI trên chế độ không: e_n = −n, u_i = w_ref,i + s_i·(kp·e_n + ∫ki·e_n),
//                        s = (+1, +1, −1, −1). Ba vòng thân không đổi (n trực giao với vx, vy, wz).
// u_i [rad/s] đổi ra PWM bằng kinematics_radps_to_pwm như cũ. File không gọi ESP-IDF (luật fwsim).
// Gain mặc định là giá trị thử trên fwsim, CHƯA kiểm trên HIL hay xe.
// ─────────────────────────────────────────

#define WHEEL_LOOP_OFF   0
#define WHEEL_LOOP_PI4   1
#define WHEEL_LOOP_NULL  2

#ifndef WHEEL_LOOP
#define WHEEL_LOOP WHEEL_LOOP_OFF
#endif

typedef struct {
    int   mode;      // WHEEL_LOOP_*; đổi lúc chạy được (fwsim so ba chế độ bằng một DLL)
    float kp;        // [-]   rad/s lệnh trên rad/s sai số
    float ki;        // [1/s]
    float i_limit;   // [rad/s] giới hạn phần tích phân
    float alpha;     // lọc bậc 1 số đo tốc độ bánh: w_f += alpha·(w − w_f); 1 = không lọc
} wheel_ctrl_params_t;

// [THỬ fwsim, 20/11] xem báo cáo khả thi 03_CODE/docs/2026-11-21_Kha_thi_vong_toc_do_tung_banh_v1.md
#define WHEEL_CTRL_PARAMS_DEFAULT { .mode = WHEEL_LOOP, .kp = 1.0f, .ki = 10.0f, .i_limit = 10.0f, .alpha = 1.0f }

typedef struct {
    float w_ref[4];   // lệnh tốc độ bánh từ động học ngược [rad/s]
    float w_f[4];     // số đo sau lọc [rad/s]
    float u[4];       // lệnh sau vòng bánh [rad/s], trước khi đổi ra PWM
    float integ[4];   // phần tích phân từng bánh (PI4); integ[0] = của chế độ không (NULL)
    float n;          // (FL + FR − RL − RR)/4 của số đo sau lọc [rad/s]
} wheel_ctrl_state_t;

void                      wheel_ctrl_init(const wheel_ctrl_params_t *p);   // NULL = mặc định
wheel_ctrl_params_t      *wheel_ctrl_params(void);
const wheel_ctrl_state_t *wheel_ctrl_state(void);
void                      wheel_ctrl_reset(void);                          // bỏ tích phân và bộ lọc

// w_ref, w_meas: FL, FR, RL, RR [rad/s]; pwm: −PWM_MAX..PWM_MAX
void wheel_ctrl_step(const float w_ref[4], const float w_meas[4], float dt, int pwm[4]);

#endif // WHEEL_CTRL_H
