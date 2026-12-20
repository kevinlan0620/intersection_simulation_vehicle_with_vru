import math
import random

import carla
import cv2
import numpy as np
import time

CAR_LENGTH = 4.70
VRU_RADIUS = 0.35
MAX_DECEL = 9.5
SAFETY_MARGIN = 2.0

# 全域或共享變數用來傳遞最新狀態到影像上顯示
hud_info = {
    "speed": 0.0,
    "distance": 0.0,
    "walker_speed": 0.0,
    "alert": False,
    "collision": False,
    "vehicle_acceleration": 0.0,
    "vehicle_jerk": 0.0
}

def driving_strategy(vehicle, throttle=0.5, brake=0.0, steer=0.0):
    """簡單的駕駛策略函式，控制車輛前進"""
    control = carla.VehicleControl()
    control.throttle = throttle
    control.brake = brake
    control.steer = steer
    vehicle.apply_control(control)

def on_collision(event):
    hud_info["collision"] = True

def process_img(image):
    """處理相機回傳的 raw 影像資料並疊加 HUD 資訊"""
    array = np.frombuffer(image.raw_data, dtype=np.dtype("uint8"))
    array = np.reshape(array, (image.height, image.width, 4))
    img_bgr = array[:, :, :3].copy()  # 轉成 OpenCV 的 BGR 格式

    # 取得當前監控數值
    speed = hud_info["speed"]
    distance = hud_info["distance"]
    walker_speed = hud_info["walker_speed"]
    alert = hud_info["alert"]
    collision = hud_info["collision"]
    acceleration = hud_info["vehicle_acceleration"]
    jerk = hud_info["vehicle_jerk"]

    # 在畫面上繪製資訊文字 (HUD)
    cv2.putText(img_bgr, f"Speed: {speed:.2f} m/s", (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv2.putText(img_bgr, f"Distance to VRU: {distance:.2f} m", (20, 70),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
    cv2.putText(img_bgr, f"VRU Speed: {walker_speed:.2f} m/s", (20, 105),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)
    cv2.putText(img_bgr, f"Vehicle Acceleration: {acceleration:.2f} m/s²", (20, 140),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)
    cv2.putText(img_bgr, f"Vehicle Jerk: {jerk:.2f} m/s³", (20, 175),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

    # 若觸發碰撞預警，畫面上顯示紅色警告標語
    if alert:
        cv2.putText(img_bgr, ">> [ALERT] COLLISION RISK! AEB ACTIVE <<", (20, 190),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 255), 2)
        # 畫面四周閃爍紅框提示
        cv2.rectangle(img_bgr, (0, 0), (image.width - 1, image.height - 1), (0, 0, 255), 6)

    if collision:
        cv2.putText(img_bgr, "COLLISION!", (20, 235),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q') or key == 27:
        hud_info["user_exit"] = True

    cv2.imshow("CARLA VRU Safety Digital Twin View", img_bgr)
    cv2.waitKey(1)

def main():
    # 1. 連線至 CARLA Server (透過 SSH 通道轉發至遠端主機)
    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    blueprint_library = world.get_blueprint_library()
    actor_list = []

    try:
        # 2. 挑選路口生成點
        spawn_points = world.get_map().get_spawn_points()
        if len(spawn_points) < 2:
            print("可用生成點不足！")
            return
        for actor in world.get_actors().filter('walker.*'):
            actor.destroy()

        # 3. 生成車輛 (Vehicle)
        vehicle_bp = blueprint_library.filter('vehicle.tesla.model3')[0]
        # vehicle = world.spawn_actor(vehicle_bp, spawn_points[0])
        # actor_list.append(vehicle)
        # print("成功生成車輛！ID:", vehicle.id)
        # car_spawn = spawn_points[0]

        vehicle = None
        for spawn_point in spawn_points:
            vehicle = world.try_spawn_actor(vehicle_bp, spawn_point)
            if vehicle is not None:
                car_spawn = spawn_point
                print(f"成功生成車輛！ID: {vehicle.id}")
                actor_list.append(vehicle)
                break

        if vehicle is None:
            print("無法找到合適的車輛生成位置！")
            return

        # 4. 生成行人 (VRU: Pedestrian) - 置於車輛前方 30 公尺處
        forward_vec = car_spawn.get_forward_vector()
        right_vec = car_spawn.get_right_vector()

        crosswalk_center = car_spawn.location + forward_vec * 28.0
        
        # vru_location = crosswalk_center + right_vec * 4.5
        
        walker_bp = blueprint_library.filter('walker.pedestrian.0001')[0]
        # vru_location = spawn_points[0].location + spawn_points[0].get_forward_vector() * 30.0
        # 避免生成在地底下，z 軸稍微墊高 0.2 公尺
        # vru_location.z = car_spawn.location.z + 0.05
        # vru_location.z += 0.2
        vru_rotation = carla.Rotation(
            pitch=car_spawn.rotation.pitch,
            yaw=car_spawn.rotation.yaw - 90.0,
            roll=car_spawn.rotation.roll
        )
        # transform_vru = carla.Transform(vru_location, spawn_points[0].rotation)
        # transform_vru = carla.Transform(vru_location, vru_rotation)
        # vru = world.spawn_actor(walker_bp, transform_vru)
        vru = None
        offset = 0
        for offset_r in [3.5, 4.0, 4.5, 3.0, 5.0]:
            # vru_location = crosswalk_center + right_vec * offset_r
            base = crosswalk_center + right_vec * offset_r
            vru_location = carla.Location(base.x, base.y, car_spawn.location.z + 0.5)
            # vru_location.z = car_spawn.location.z + 0.5  # z 軸墊高 0.5m 避免卡入人行道邊緣
            transform_vru = carla.Transform(vru_location, vru_rotation)
            
            # 使用 try_spawn_actor 避免爆炸
            vru = world.try_spawn_actor(walker_bp, transform_vru)
            if vru is not None:
                print(f"成功生成行人 (VRU)！偏移距離: {offset_r}m, ID: {vru.id}")
                offset = offset_r
                break

        if vru is None:
            print("無法找到合適的行人生成位置（皆發生碰撞），請更換生成點！")
            return

        actor_list.append(vru)
        print("成功生成行人 (VRU)！ID:", vru.id)

        controller_bp = blueprint_library.find('controller.ai.walker')
        vru_controller = world.spawn_actor(controller_bp, carla.Transform(), attach_to=vru)
        actor_list.append(vru_controller)


        # 5. 掛載前視 RGB 攝影機到車輛上
        camera_bp = blueprint_library.find('sensor.camera.rgb')
        camera_bp.set_attribute('image_size_x', '960')
        camera_bp.set_attribute('image_size_y', '540')
        camera_bp.set_attribute('fov', '90')

        # 架設在車輛引擎蓋上方 (前移 1.2m, 高度 1.8m)
        camera_transform = carla.Transform(carla.Location(x=1.2, z=1.8))
        camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)
        actor_list.append(camera)

        # 監聽攝影機回傳影像
        camera.listen(process_img)

        collision_bp = blueprint_library.find('sensor.other.collision')
        collision_sensor = world.spawn_actor(collision_bp, carla.Transform(), attach_to=vehicle)
        actor_list.append(collision_sensor)
        collision_sensor.listen(on_collision)


        # target_location = crosswalk_center - right_vec * 4.5
        base = crosswalk_center - right_vec * offset
        target_location = carla.Location(base.x, base.y, car_spawn.location.z + 0.5)

        walk_dir = carla.Vector3D(-right_vec.x, -right_vec.y, 0.0)
        # vru_controller.start()
        # vru_controller.go_to_location(target_location)

        print("行人已啟動，等待行人進入斑馬線預備區...")
        for _ in range(25):
            world.wait_for_tick()
            time.sleep(0.1)

        print("車輛起步！")

        # 6. 控制車輛以固定油門向行人方向行駛
        # vehicle.apply_control(carla.VehicleControl(throttle=0.45))
        # agressive but not safe driving strategy
        current_throttle = 0.3
        current_brake = 0.0
        driving_strategy(vehicle, throttle=current_throttle, brake=current_brake, steer=0.0)

        # 7. 衝突監測與預測迴圈 (依據論文 Eq. 2: ||s_v(t) - s_vru(t)|| <= d_c)
        d_c = 10.0  # 安全衝突距離門檻 (公尺)
        print("\n開始衝突監控與影像即時顯示...")

        step_counter = 0
        current_walker_speed = 1.2  # 初始步速 (m/s)
        # vru_controller.set_max_speed(current_walker_speed)
        vru.apply_control(carla.WalkerControl(direction=walk_dir, speed=current_walker_speed))
        prev_accel = None  # 用於計算 Jerk 的前一個加速度值
        jerk_magnitude = 0.0  # 初始化 Jerk 純量大小
        while True:
            if hud_info.get("user_exit", False):
                print("\n使用者透過 OpenCV 視窗觸發退出。")
                break
            world.wait_for_tick()

            # 計算當前車輛與行人資訊
            loc_v = vehicle.get_location()
            loc_vru = vru.get_location()
            distance = loc_v.distance(loc_vru)
            vel_v = vehicle.get_velocity()
            speed_v = (vel_v.x**2 + vel_v.y**2 + vel_v.z**2)**0.5
            vel_vru = vru.get_velocity()
            speed_vru = (vel_vru.x**2 + vel_vru.y**2 + vel_vru.z**2)**0.5
            accer_v = vehicle.get_acceleration()
            accer_v_magnitude = (accer_v.x**2 + accer_v.y**2 + accer_v.z**2)**0.5
            snapshot = world.get_snapshot()
            dt = snapshot.timestamp.delta_seconds
            if prev_accel is not None and dt > 0:
            # 3. 計算各軸的 Jerk (m/s^3)
                jerk_x = (accer_v.x - prev_accel.x) / dt
                jerk_y = (accer_v.y - prev_accel.y) / dt
                jerk_z = (accer_v.z - prev_accel.z) / dt
                # 計算總 Jerk 純量大小
                jerk_magnitude = math.sqrt(jerk_x**2 + jerk_y**2 + jerk_z**2)
            step_counter += 1
            if step_counter % 10 == 0:
                # 隨機步速區間 0.5 m/s (慢走) ~ 2.4 m/s (小跑)
                current_walker_speed = random.uniform(0.5, 2.4)
                # vru_controller.set_max_speed(current_walker_speed)
                vru.apply_control(carla.WalkerControl(direction=walk_dir, speed=current_walker_speed))


            # 更新全域 HUD 資訊
            hud_info["speed"] = speed_v
            hud_info["distance"] = distance
            hud_info["walker_speed"] = speed_vru
            hud_info["vehicle_acceleration"] = accer_v_magnitude
            hud_info["vehicle_jerk"] = jerk_magnitude

            # Match the soft, medium, and hard thresholds in local_mc_sim.py.
            base_distance = CAR_LENGTH / 2.0 + VRU_RADIUS + SAFETY_MARGIN
            d_c_soft = speed_v ** 2 / (2 * 0.1 * MAX_DECEL) + base_distance
            d_c_medium = speed_v ** 2 / (2 * 0.5 * MAX_DECEL) + base_distance
            d_c_hard = speed_v ** 2 / (2 * MAX_DECEL) + base_distance
            if distance <= d_c_soft:
                current_throttle = 0.0
                current_brake = 0.1
                driving_strategy(vehicle, throttle=current_throttle, brake=current_brake, steer=0.0)
                if distance <= d_c_medium:
                    current_brake = 0.5
                    driving_strategy(vehicle, throttle=current_throttle, brake=current_brake, steer=0.0)
                    if distance <= d_c_hard:
                        hud_info["alert"] = True
                        print(f">> [ALERT] 距離 {distance:.2f}m <= 硬門檻 {d_c_hard:.2f}m！觸發緊急煞車！<<") 
                        current_brake = 1.0
                        driving_strategy(vehicle, throttle=current_throttle, brake=current_brake, steer=0.0)
            elif hud_info["alert"]:
                hud_info["alert"] = False
                current_throttle = 0.3
                current_brake = 0.0
                driving_strategy(vehicle, throttle=current_throttle, brake=current_brake, steer=0.0)
            prev_accel = accer_v
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\n使用者手動中止執行。")
    finally:
        print("\n清理模擬環境中的 Actor 物件...")
        # 停止相機感測器
        if 'camera' in locals() and camera.is_alive:
            try:
                camera.stop()
            except Exception:
                pass
        if client and actor_list:
            client.apply_batch([carla.command.DestroyActor(x) for x in actor_list if x.is_alive])
        cv2.destroyAllWindows()
        print("清理完成！")

if __name__ == '__main__':
    main()