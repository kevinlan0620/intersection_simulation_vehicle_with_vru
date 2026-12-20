import math
import random
import numpy as np

# 模擬與物理常數設定 (對齊 Tesla Model 3 與 CARLA 預設值)
DT = 0.05                  # 時間步長 (s)
MAX_SIM_TIME = 15.0        # 單次模擬最大秒數 (s)
CROSSWALK_X = 28.0         # 行人穿越道距離起點 (m)[cite: 1, 2, 3]
CAR_LENGTH = 4.70          # 車長 (m)
CAR_WIDTH = 1.85           # 車寬 (m)
VRU_RADIUS = 0.35          # 行人碰撞半徑 (m)
MAX_ACCEL = 4.5            # throttle=1.0 時的最大加速度 (m/s^2)
MAX_DECEL = 9.5            # brake=1.0 時的最大減速度 (m/s^2)
DRAG_COEFF = 0.015         # 空氣與滾動阻力係數

def check_collision(car_x, car_y, vru_x, vru_y):
    """2D 軸對齊邊界框 (AABB) 與圓形行人之精確碰撞判定"""
    half_l = CAR_LENGTH / 2.0
    half_w = CAR_WIDTH / 2.0
    # 找出車身矩形上距離行人中心最近的點
    closest_x = max(car_x - half_l, min(vru_x, car_x + half_l))
    closest_y = max(car_y - half_w, min(vru_y, car_y + half_w))
    dist_sq = (vru_x - closest_x) ** 2 + (vru_y - closest_y) ** 2
    return dist_sq <= (VRU_RADIUS ** 2)

def run_single_episode(mode: str, randomize_init: bool = True) -> dict:
    """
    執行單次無視覺化情境模擬
    mode: 'aggressive' | 'greedy_safe' | 'overconservative'
    """
    # 1. 初始化車輛狀態 (位於原點，車頭朝 +x)
    car_x = 0.0
    car_y = 0.0
    speed_v = 0.0
    prev_accel = 0.0

    # 2. 初始化行人狀態 (位於前方 28m，右側 offset_r 處，朝 -y 移動)[cite: 1, 2, 3]
    offset_r = random.choice([3.5, 4.0, 4.5, 3.0, 5.0]) if randomize_init else 3.5
    vru_x = CROSSWALK_X
    vru_y = offset_r
    walker_speed = 1.2

    # 模擬前 25 個 ticks 行人先起步進入預備區[cite: 1, 2, 3]
    for _ in range(25):
        vru_y -= walker_speed * DT

    # 3. 依據模式設定初始油門與煞車[cite: 1, 2, 3]
    if mode in ('aggressive', 'greedy_safe'):
        throttle = 1.0
        brake = 0.0
    elif mode == 'overconservative':
        throttle = 0.3
        brake = 0.0
    else:
        raise ValueError(f"未知的模式: {mode}")

    alert = False
    collided = False
    min_distance = float('inf')
    max_jerk = 0.0

    steps = int(MAX_SIM_TIME / DT)
    for step in range(1, steps + 1):
        # 計算車與行人中心歐氏距離 (對應 CARLA location.distance)[cite: 1, 2, 3]
        distance = math.hypot(car_x - vru_x, car_y - vru_y)
        min_distance = min(min_distance, distance)

        # 檢查幾何外框是否發生實際物理碰撞
        if check_collision(car_x, car_y, vru_x, vru_y):
            collided = True
            break

        # 若車輛已經完全通過行人後方 5 公尺，提早結束此回合以加速運算
        if car_x - (CAR_LENGTH / 2.0) > vru_x + 5.0:
            break

        # 每 10 步隨機更新行人步速 [0.5, 2.4] m/s[cite: 1, 2, 3]
        if step % 10 == 0:
            walker_speed = random.uniform(0.5, 2.4)

        # 計算當前車輛加速度與 Jerk (包含一階低通濾波模擬煞車/動力系統響應延遲)
        target_accel = (throttle * MAX_ACCEL) - (brake * MAX_DECEL) - (DRAG_COEFF * speed_v ** 2)
        # 若車速為 0 且無油門，煞車不會讓車子倒退
        if speed_v <= 0.0 and target_accel < 0.0:
            target_accel = 0.0

        # 動力系統響應平滑化 (時間常數 tau = 0.1s)
        alpha = DT / (0.1 + DT)
        accel_v = prev_accel + alpha * (target_accel - prev_accel)
        jerk = abs(accel_v - prev_accel) / DT
        max_jerk = max(max_jerk, jerk)

        # --- 各模式的決策控制邏輯 (完全對齊原始程式碼) ---
        if mode == 'aggressive':
            if jerk > 5.0:
                throttle = max(0.0, throttle - 0.1)
            # d_c = ((speed_v * distance / (car_x - vru_x)  + 1.2 * distance / (car_y - vru_y))** 2) / (2 * MAX_DECEL * distance / (car_x - vru_x)) + CAR_LENGTH / 2.0 + VRU_RADIUS + 1.0  # 安全距離 = 停車距離 + 車長/2 + 行人半徑 + 1m margin
            d_c = (speed_v ** 2) / (2 * MAX_DECEL) + CAR_LENGTH / 2.0 + VRU_RADIUS + 2.0  # 安全距離 = 停車距離 + 車長/2 + 行人半徑 + 1m margin
            if distance <= d_c:
                alert = True  # 僅警報，未煞車[cite: 1]
            elif alert:
                alert = False

        elif mode == 'greedy_safe':
            if jerk > 5.0:
                throttle = max(0.0, throttle - 0.1)
            # d_c = ((speed_v * distance / (car_x - vru_x) + 1.2 * distance / (car_y - vru_y))** 2) / (2 * MAX_DECEL * distance / (car_x - vru_x)) + CAR_LENGTH / 2.0 + VRU_RADIUS + 3.0  # 安全距離 = 停車距離 + 車長/2 + 行人半徑 + 1m margin
            d_c = (speed_v ** 2) / (2 * MAX_DECEL) + CAR_LENGTH / 2.0 + VRU_RADIUS + 2.0  # 安全距離 = 停車距離 + 車長/2 + 行人半徑 + 1m margin
            if distance <= d_c:
                alert = True
                throttle = 0.0
                brake = 1.0
            elif alert:
                alert = False
                throttle = 1.0
                brake = 0.0

        elif mode == 'overconservative':
            # d_c_soft = (speed_v ** 2) / (2 * 2.0) + 5.0
            # d_c_medium = (speed_v ** 2) / (2 * 5.0) + 5.0
            # d_c_hard = (speed_v ** 2) / (2 * 10.0) + 5.0
            d_c_soft = (speed_v ** 2) / (2 * 0.1 * MAX_DECEL) + CAR_LENGTH / 2.0 + VRU_RADIUS + 2.0
            d_c_medium = (speed_v ** 2) / (2 * 0.5 * MAX_DECEL) + CAR_LENGTH / 2.0 + VRU_RADIUS + 2.0
            d_c_hard = (speed_v ** 2) / (2 * MAX_DECEL) + CAR_LENGTH / 2.0 + VRU_RADIUS + 2.0
            if distance <= d_c_soft:
                throttle = 0.0
                brake = 0.1
                if distance <= d_c_medium:
                    brake = 0.5
                    if distance <= d_c_hard:
                        alert = True
                        brake = 1.0
            elif alert:
                alert = False
                throttle = 0.3
                brake = 0.0

        # 更新運動學狀態 (半隱式歐拉法)
        speed_v = max(0.0, speed_v + accel_v * DT)
        car_x += speed_v * DT
        vru_y -= walker_speed * DT
        prev_accel = accel_v

    return {
        "collided": collided,
        "min_distance": min_distance,
        "max_jerk": max_jerk,
        "final_speed": speed_v
    }

def evaluate_all_modes(num_trials: int = 10000, seed: int = 42):
    """對三種模式各執行 N 次蒙地卡羅模擬並輸出統計報表"""
    modes = ['aggressive', 'greedy_safe', 'overconservative']
    print(f"開始執行蒙地卡羅無視覺化碰撞模擬 (每種模式 {num_trials:,} 次)...\n")
    print(f"{'模式 (Strategy)':<18} | {'撞擊機率':<10} | {'平均最小距離':<12} | {'平均最大 Jerk':<14}")
    print("-" * 65)

    for mode in modes:
        random.seed(seed)  # 固定隨機種子，確保三種模式面對完全相同的行人隨機軌跡
        results = [run_single_episode(mode, randomize_init=True) for _ in range(num_trials)]
        
        collision_prob = sum(r["collided"] for r in results) / num_trials * 100.0
        avg_min_dist = np.mean([r["min_distance"] for r in results])
        avg_max_jerk = np.mean([r["max_jerk"] for r in results])
        
        print(f"{mode:<18} | {collision_prob:>8.2f}% | {avg_min_dist:>10.2f} m | {avg_max_jerk:>10.2f} m/s³")

if __name__ == "__main__":
    evaluate_all_modes(num_trials=10000)