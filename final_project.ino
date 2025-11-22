#include <DynamixelShield.h>
#include <stdlib.h>

#if defined(ARDUINO_AVR_UNO) || defined(ARDUINO_AVR_MEGA2560)
#include <SoftwareSerial.h>
SoftwareSerial soft_serial(7, 8);  // DYNAMIXELShield UART RX/TX
#define DEBUG_SERIAL soft_serial
#elif defined(ARDUINO_SAM_DUE) || defined(ARDUINO_SAM_ZERO)
#define DEBUG_SERIAL SerialUSB
#else
#define DEBUG_SERIAL Serial
#endif

const float DXL_PROTOCOL_VERSION = 2.0;
DynamixelShield dxl;

// -------------------- Interfaces --------------------
int total_legs = 4;
int num_joint_in_leg = 2;
float init_time = 5.0f;

// -------------------- 每条腿独立参数 --------------------
float semicircle_start_x[4] = {6.5f, 6.5f, -10.0f, -10.0f};
float semicircle_start_y[4] = {8.0f, 8.0f, 8.0f, 8.0f};
float semicircle_end_x[4]   = {14.5f,  14.5f,  0.0f,  0.0f};
float semicircle_end_y[4]   = {8.0f, 8.0f, 8.0f, 8.0f};
float semicircle_height[4]  = {5.0f,  5.0f,  4.0f,  4.0f};

// -------------------- 每条腿的直线时间 -------------------
float total_cycle = 4.0f; // 固定周期 1 秒
float straight_time[4] = {3.0f, 3.0f, 3.0f, 3.0f}; // 每条腿单独设置
// float phase_offset[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // 单位：周期（0–1）
// float phase_offset[4] = {0.0f, 0.5f, 0.5f, 0.0f};   // trot
// float phase_offset[4] = {0.0f, 0.0f, 0.5f, 0.5f};   // pace
// float phase_offset[4] = {0.0f, 0.0f, 0.5f, 0.5f};   // bound
// float phase_offset[4] = {0.0f, 0.25f, 0.5f, 0.75f}; // walkA
// float phase_offset[4] = {0.0f, 0.5f, 0.75f, 0.25f}; // walkB
// float phase_offset[4] = {0.0f, 0.33f, 0.66f, 0.99f}; // crawl
// float phase_offset[4] = {0.0f, 0.0f, 0.0f, 0.0f};   // pronk
float phase_offset[4] = {0.0f, 0.5f, 0.45f, 0.05f};  


float L1[4] = {6.5f, 6.5f, 6.5f, 6.5f};
float L2[4] = {7.5f, 7.5f, 5.5f, 5.5f};

// Servo IDs for each leg: [hip, knee]
uint8_t IDs[4][2] = {
  {3, 1}, // LF
  {5, 6}, // LR
  {4, 2}, // RF
  {7, 8}, // RR
};

// Servo rotation directions: 1=CW, 0=CCW
uint8_t Directions[4][2] = {
  {0, 1},
  {1, 0},
  {0, 1},
  {1, 0},
};

// Zeroing offset (deg)
int Leg_zeroing_offset[4][2] = {
  {60, 120},
  {120, 60},
  {60, 300}, //300
  {120, 240},
};

// Initial offset (deg)
int Leg_init_offset[4][2] = {
  {0, 0},
  {0, 0},
  {180, 0},
  {180, 0},
};


float cx[4], cy[4], radius[4], dx_val[4], t_arc[4];
const unsigned long CONTROL_PERIOD_US = 20000;   //20000 = 50hz
unsigned long last_control_time = 0;

// -------------------- Motion parameters --------------------
long start_time;
bool elbow_down = true;

// -------------------- 函数定义 --------------------
void forward_kinematics(int leg, float theta1, float theta2, float &x, float &y) {
  float t1 = radians(theta1);
  float t2 = radians(theta2);
  x = L1[leg] * cos(t1) + L2[leg] * cos(t1 + t2);
  y = L1[leg] * sin(t1) + L2[leg] * sin(t1 + t2);
}

bool inverse_kinematics(int leg, float x, float y, float &theta1_deg, float &theta2_rel_deg, bool elbow_down = true) {
  float r2 = x * x + y * y;
  float c2 = (r2 - L1[leg] * L1[leg] - L2[leg] * L2[leg]) / (2.0f * L1[leg] * L2[leg]);
  c2 = constrain(c2, -1.0f, 1.0f);

  float q2_rel = elbow_down ? -acosf(c2) : acosf(c2);
  float q1_abs = atan2f(y, x) - atan2f(L2[leg] * sinf(q2_rel), L1[leg] + L2[leg] * cosf(q2_rel));

  theta1_deg = degrees(q1_abs);
  theta2_rel_deg = degrees(q2_rel);
  return true;
}

// -------------------- 使用预计算参数的 target 生成 --------------------
void get_semicircle_target(int leg, float t_sec, float &x, float &y) {
  float T = total_cycle;

  float t = t_sec + phase_offset[leg] * T;
  while (t >= T) t -= T;

  float t_straight = straight_time[leg];

  if (t < t_straight) {
    float alpha = t / t_straight;
    x = semicircle_end_x[leg] - alpha * dx_val[leg];
    y = semicircle_end_y[leg];
  }
  else {
    float tau = (t - t_straight) / t_arc[leg];
    float theta = M_PI * tau;

    x = cx[leg] - radius[leg] * cosf(theta);
    y = cy[leg] - semicircle_height[leg] * sinf(theta);
  }
}

// -------------------- 矩形轨迹生成函数 --------------------
void get_rectangular_target(int leg, float t_sec, float &x, float &y) {
  float T = total_cycle;
  
  // 1. 计算带相位的归一化时间
  float t = t_sec + phase_offset[leg] * T;
  while (t >= T) t -= T;

  // 2. 定义关键时间节点
  float t_stance = straight_time[leg]; // 支撑相时间（脚在地上的时间）
  float t_swing = T - t_stance;        // 摆动相总时间（脚在空中的时间）

  // 为了画出长方形，我们需要把摆动相分为：抬起 -> 平移 -> 放下
  // 这里按比例分配时间：15%抬起，70%平移，15%放下
  float t_lift   = t_swing * 0.15f;
  float t_return = t_swing * 0.70f;
  float t_drop   = t_swing - t_lift - t_return;

  // 3. 定义关键坐标
  // 注意：Y轴向下为正，所以抬腿时 Y 值变小 (y_ground -> y_air)
  float y_ground = semicircle_end_y[leg];            // 地面高度 (如 8.0)
  float y_air    = y_ground - semicircle_height[leg]; // 空中高度 (如 4.0)
  
  // 支撑相是从 End 移动到 Start (向后划)，摆动相是从 Start 回到 End (向前迈)
  float x_front = semicircle_end_x[leg];   
  float x_back  = semicircle_start_x[leg]; 

  // 4. 状态机：根据当前时间 t 决定处于长方形的哪条边
  
  // --- 阶段 A: 支撑相 (Stance) ---
  // 动作：脚在地上，水平向后划 (X: Front -> Back, Y: Ground)
  if (t < t_stance) {
    float alpha = t / t_stance; // 0.0 -> 1.0
    x = x_front - alpha * (x_front - x_back);
    y = y_ground;
  }
  // --- 阶段 B: 抬腿 (Lift) ---
  // 动作：垂直向上 (X: Back, Y: Ground -> Air)
  else if (t < t_stance + t_lift) {
    float alpha = (t - t_stance) / t_lift;
    x = x_back;
    y = y_ground - alpha * (y_ground - y_air);
  }
  // --- 阶段 C: 空中回摆 (Return) ---
  // 动作：水平向前迈 (X: Back -> Front, Y: Air)
  else if (t < t_stance + t_lift + t_return) {
    float alpha = (t - t_stance - t_lift) / t_return;
    x = x_back + alpha * (x_front - x_back);
    y = y_air;
  }
  // --- 阶段 D: 落腿 (Drop) ---
  // 动作：垂直向下 (X: Front, Y: Air -> Ground)
  else {
    float alpha = (t - t_stance - t_lift - t_return) / t_drop;
    x = x_front;
    y = y_air + alpha * (y_ground - y_air);
  }
}


// -------------------- Setup --------------------
void setup() {
  DEBUG_SERIAL.begin(115200);
  dxl.begin(1000000);
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);

  for (int leg = 0; leg < total_legs; leg++) {
    for (int j = 0; j < num_joint_in_leg; j++) {
      dxl.torqueOff(IDs[leg][j]);
      dxl.setOperatingMode(IDs[leg][j], OP_POSITION);
      dxl.torqueOn(IDs[leg][j]);
    }
  }

  for (int leg = 0; leg < 4; leg++) {
    cx[leg] = (semicircle_start_x[leg] + semicircle_end_x[leg]) * 0.5f;
    cy[leg] = (semicircle_start_y[leg] + semicircle_end_y[leg]) * 0.5f;
    dx_val[leg] = semicircle_end_x[leg] - semicircle_start_x[leg];
    radius[leg] = fabs(dx_val[leg]) * 0.5f;
    t_arc[leg] = total_cycle - straight_time[leg];
  }
  start_time = millis();
}

// -------------------- 主循环 --------------------
void loop() {
  unsigned long now = micros();
  if (now - last_control_time < CONTROL_PERIOD_US) {
    return;   // 没到时间 → 不执行控制
  }
  last_control_time = now;

  long elapsed = millis() - start_time;
  float t = elapsed / 1000.0f;

  // 初始化阶段
  if (t < init_time) {
    for (int leg = 0; leg < total_legs; leg++) {
      for (int j = 0; j < num_joint_in_leg; j++) {
        float desired = Leg_zeroing_offset[leg][j] + Leg_init_offset[leg][j];
        while (desired < 0.0) desired += 360.0;
        while (desired >= 360.0) desired -= 360.0;
        if (Directions[leg][j] == 1)
          desired = 360.0 - desired;
        dxl.setGoalPosition(IDs[leg][j], desired, UNIT_DEGREE);
      }
    }
    delay(20);
    return;
  }

  // 正常运行阶段
  float temp_t = t - init_time;
  for (int leg = 0; leg < total_legs; leg++) {
    float x_ref, y_ref;
    // get_semicircle_target(leg, temp_t, x_ref, y_ref);
    get_rectangular_target(leg, temp_t, x_ref, y_ref);

    float theta1 = 0.0f, theta2 = 0.0f;
    // elbow_down = (leg < 2) ? false : true;
    inverse_kinematics(leg, x_ref, y_ref, theta1, theta2, elbow_down);

    float thetas[2] = {theta1, theta2};
    for (int j = 0; j < 2; j++) {
      thetas[j] += Leg_zeroing_offset[leg][j];
      // thetas[j] += Leg_init_offset[leg][j];
      while (thetas[j] < 0.0) thetas[j] += 360.0;
      while (thetas[j] >= 360.0) thetas[j] -= 360.0;
    }

    DEBUG_SERIAL.print("Leg ");
    DEBUG_SERIAL.print(leg);
    DEBUG_SERIAL.print(" | ");

    for (int j = 0; j < num_joint_in_leg; j++) {
      float desired_pos = thetas[j];
      if (Directions[leg][j] == 1)
        desired_pos = 360.0 - desired_pos;

      dxl.setGoalPosition(IDs[leg][j], desired_pos, UNIT_DEGREE);

      DEBUG_SERIAL.print("Joint ");
      DEBUG_SERIAL.print(j);
      DEBUG_SERIAL.print("(ID=");
      DEBUG_SERIAL.print(IDs[leg][j]);
      DEBUG_SERIAL.print("): ");
      DEBUG_SERIAL.print(desired_pos, 2);
      DEBUG_SERIAL.print("° ");
      if (j < num_joint_in_leg - 1) DEBUG_SERIAL.print("| ");
    }

    float x_now, y_now;
    forward_kinematics(leg, theta1, theta2, x_now, y_now);
    DEBUG_SERIAL.print(" | FK(x,y)=");
    DEBUG_SERIAL.print(x_now, 2);
    DEBUG_SERIAL.print(", ");
    DEBUG_SERIAL.print(y_now, 2);
    DEBUG_SERIAL.print(" cm");
    DEBUG_SERIAL.println();
  }

  DEBUG_SERIAL.println("--------------------------------");
  // delay(20);
}
