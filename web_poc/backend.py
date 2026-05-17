import pybullet as p
import pybullet_data
import asyncio
import websockets
import json
import math
import os
import sys
import threading
import http.server
import socketserver
import functools

# PyBullet'i arayüzsüz (DIRECT) modda başlatıyoruz
physicsClient = p.connect(p.DIRECT)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# Robotu yükleme
base_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
urdf_path = os.path.join(base_path, "robot kolu", "robots", "kr5sixx_r650wp_description.URDF")

print(f"Loading URDF from: {urdf_path}")
robotId = p.loadURDF(urdf_path, useFixedBase=True)

# Hareketli eklemleri (Joints) ve Uç Noktayı (End Effector) bul
num_joints = p.getNumJoints(robotId)
movable_joints = []
joint_names = []
end_effector_index = -1

for i in range(num_joints):
    info = p.getJointInfo(robotId, i)
    if info[2] != p.JOINT_FIXED:
        movable_joints.append(i)
        joint_names.append(info[1].decode('utf-8'))
    link_name = info[12].decode('utf-8')
    if "palm" in link_name.lower():
        end_effector_index = i

print("Movable joints:", joint_names)
print("End Effector Index:", end_effector_index)

def set_robot_joint_angles(angles):
    for idx, joint_index in enumerate(movable_joints):
        p.resetJointState(robotId, joint_index, targetValue=angles[idx])
        p.setJointMotorControl2(robotId, joint_index, p.POSITION_CONTROL, targetPosition=angles[idx], force=500.0)

set_robot_joint_angles([0.0, 0.4, 0.0, 0.0, 0.0, 0.0])

# =================================================================
# SAHNE NESNELERİ (PHASE 1 - Scene Objects)
# Koordinat Sistemi: PyBullet Z-up
# Three.js'e geçiş: [x, y, z] -> [x, z, -y]
# =================================================================

def create_box_body(half_extents, position, mass=0, color=[0.5, 0.5, 0.5, 1]):
    """Yardımcı: PyBullet'te kutu kolizyon + görsel oluştur"""
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents)
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half_extents, rgbaColor=color)
    body_id = p.createMultiBody(
        baseMass=mass,
        baseCollisionShapeIndex=col,
        baseVisualShapeIndex=vis,
        basePosition=position
    )
    return body_id

# --- Robot Kaidesi (Pedestal) ---
# Robotun hemen altında, zemine oturan sağlam kaide
pedestal_id = create_box_body(
    half_extents=[0.22, 0.22, 0.03],
    position=[0, 0, -0.03],
    mass=0,
    color=[0.2, 0.2, 0.25, 1]
)

# --- Zemin (Ground Plane) ---
# Kutunun sonsuzluğa düşmesini engellemek için Z=0 seviyesinin altında geniş bir zemin
ground_id = create_box_body(
    half_extents=[2.0, 2.0, 0.01],
    position=[0, 0, -0.05],
    mass=0,
    color=[0.7, 0.7, 0.75, 1]
)

# İlk açılışta masalar, kutu ve Thor çekici spawn edilmiyor (Sade Mod). Sadece Kaide ve Zemin var.
print("Sahne nesneleri olusturuldu: Kaide, Zemin")

# Tüm sabit sahne nesnesinin pozisyon ve boyut bilgileri
# Frontend Three.js'e gönderilecek format
SCENE_DATA = {
    "type": "scene_objects",
    "objects": [
        {
            "id": "pedestal",
            "label": "Robot Kaidesi",
            "pos": [0, 0, -0.03],         # PyBullet [x, y, z]
            "size": [0.44, 0.44, 0.06],    # [wx, wy, wz] (tam boyut)
            "color": "#34343f",
            "castShadow": True,
            "category": "structure"
        },
        # Zemin
        {
            "id": "ground_plane",
            "label": "Zemin",
            "pos": [0, 0, -0.05],
            "size": [4.0, 4.0, 0.02],
            "color": "#b0b0b5",
            "castShadow": False,
            "category": "structure"
        },
        # İlk açılışta masalar ve kutu yok (Sade Mod). Sadece Kaide ve Zemin var.
    ]
}

async def send_tcp_and_joints(websocket):
    # Eklemleri al
    joint_states = p.getJointStates(robotId, movable_joints)
    current_angles = [state[0] for state in joint_states]
    
    # Uç nokta (TCP) pozisyon ve oryantasyonunu al
    if end_effector_index != -1:
        state = p.getLinkState(robotId, end_effector_index)
        pos = state[4] # worldLinkFramePosition (meters)
        orn = state[5] # worldLinkFrameOrientation (quaternion)
        euler = p.getEulerFromQuaternion(orn)
        await websocket.send(json.dumps({
            'type': 'joint_state', 
            'angles': current_angles,
            'tcp_pos': pos,
            'tcp_orn': orn,
            'tcp_euler': euler
        }))
    else:
        await websocket.send(json.dumps({'type': 'joint_state', 'angles': current_angles}))

connected_clients = set()

async def handler(websocket):
    global spawned_objects, object_counter, active_gripper_constraint
    print("Web Arayuzu Baglandi (Three.js Frontend)!")
    connected_clients.add(websocket)
    try:
        async for message in websocket:
            data = json.loads(message)
            msg_type = data.get('type')
            
            # 1. İlk Bağlantıda Mevcut Durumu Gönderme
            if msg_type == 'get_initial' or msg_type == 'get_scene':
                await websocket.send(json.dumps(SCENE_DATA))
                await send_scene_data(websocket)
                
            # 2. İleri Kinematik Kontrolü (Açı Değişimi)
            elif msg_type == 'set_joints' or msg_type == 'fk_update':
                angles = data['angles']
                set_robot_joint_angles(angles)
                p.stepSimulation()
                await send_scene_data(websocket)
                
            # 3. Ters Kinematik Kontrolü (Arayüzden Manuel IK)
            elif msg_type == 'ik_request' or msg_type == 'ik_update':
                target_pos = data.get('position', data.get('pos', [0.4, 0.0, 0.4]))
                target_euler = data.get('rotation', data.get('euler', [0, -math.pi/2, 0]))
                target_orn = p.getQuaternionFromEuler(target_euler)
                
                # URDF limitlerini zorlayarak tam 180 derece aralığını kullanan IK
                lower_limits = [p.getJointInfo(robotId, i)[8] for i in movable_joints]
                upper_limits = [p.getJointInfo(robotId, i)[9] for i in movable_joints]
                joint_ranges = [upper - lower for lower, upper in zip(lower_limits, upper_limits)]
                rest_poses = [0.0, 0.4, 0.0, 0.0, 0.0, 0.0]
                
                ik_angles = p.calculateInverseKinematics(
                    robotId, end_effector_index, target_pos, target_orn,
                    lowerLimits=lower_limits, upperLimits=upper_limits,
                    jointRanges=joint_ranges, restPoses=rest_poses,
                    maxNumIterations=200, residualThreshold=1e-4
                )
                set_robot_joint_angles(ik_angles)
                    
                p.stepSimulation()
                await send_scene_data(websocket)

            # 4. Dinamik Nesne Sahneye Ekleme
            elif msg_type == 'spawn_object':
                object_counter += 1
                obj_id = f"object_{object_counter}"
                o_type = data.get("obj_type", "kutu")
                pos = data.get("pos", [0.4, 0.0, 0.1])
                ori = data.get("ori", [0, 0, 0])
                size = data.get("size", [0.2, 0.2, 0.2])
                color = data.get("color", [0.8, 0.3, 0.1, 1.0])
                
                b_id = create_primitive_shape(o_type, size, color)
                p.resetBasePositionAndOrientation(b_id, pos, p.getQuaternionFromEuler(ori))
                
                spawned_objects[obj_id] = {
                    "bullet_id": b_id, "type": o_type, "pos": pos, "ori": ori, "size": size, "color": color
                }
                p.stepSimulation()
                await send_scene_data(websocket)
                
            # 5. Arayüz Kartlarından Canlı Pozisyon ve Rotasyon Güncelleme
            elif msg_type == 'update_object':
                obj_id = data.get("obj_id")
                if obj_id in spawned_objects:
                    info = spawned_objects[obj_id]
                    pos = data.get("pos", info["pos"])
                    ori = data.get("ori", info["ori"])
                    
                    p.resetBasePositionAndOrientation(info["bullet_id"], pos, p.getQuaternionFromEuler(ori))
                    info["pos"] = pos
                    info["ori"] = ori
                    p.stepSimulation()
                await send_scene_data(websocket)
                
            # 6. Dinamik Nesneyi Sahneden Silme
            elif msg_type == 'delete_object':
                obj_id = data.get("obj_id")
                if obj_id in spawned_objects:
                    p.removeBody(spawned_objects[obj_id]["bullet_id"])
                    del spawned_objects[obj_id]
                    p.stepSimulation()
                await send_scene_data(websocket)
                
            # 7. Seçilen Nesneler Arasında Dinamik Al-Bırak Döngüsü Çalıştırma
            elif msg_type == 'plan_pick_place':
                item_id = data.get("item_id")
                target_platform_id = data.get("target_id")
                approach_offset = float(data.get("approach_offset", 0.1))
                
                if item_id in spawned_objects and target_platform_id in spawned_objects:
                    item_bullet = spawned_objects[item_id]["bullet_id"]
                    platform_bullet = spawned_objects[target_platform_id]["bullet_id"]
                    
                    if item_id == "thor_hammer_uzay":
                        print("[SCI-FI CHOREOGRAPHY] Thor'un Çekici Mjolnir Özel Fırlatma ve Yakalama Yörüngesi Başlıyor!!!", flush=True)
                        # Çekicin masadaki konumu
                        pick_x = -0.70
                        pick_y = 0.15
                        pick_z = 0.55 # Sapının en üst ucu!
                        
                        # Fırlatma hedef hızları ve fırlatma sonrası havada yakalama konumu
                        throw_y = -1.5
                        catch_z = 0.75
                        
                        plat_pos, _ = p.getBasePositionAndOrientation(platform_bullet)
                        place_x = plat_pos[0] - 0.12
                        place_y = plat_pos[1]
                        place_z = plat_pos[2] + 0.15
                        
                        pick_ori = [0, -math.pi/2, math.pi]
                        place_ori = [0, -math.pi/2, 0.0]
                        via_ori = [0, -math.pi/2, math.pi/2]
                        
                        waypoints = [
                            # 1. Çekicin sapının üstüne yaklaşma
                            {"pos": [pick_x, pick_y, pick_z + 0.15], "ori": pick_ori, "seed_j1": math.pi, "action": "none"},
                            # 2. Sapın en ucundan tutma
                            {"pos": [pick_x, pick_y, pick_z], "ori": pick_ori, "seed_j1": math.pi, "action": "attach", "target_obj_bullet_id": item_bullet, "item_height": 0.05},
                            # 3. Geriye doğru gerilme (Wind up)
                            {"pos": [pick_x + 0.15, pick_y + 0.1, pick_z + 0.25], "ori": pick_ori, "seed_j1": math.pi, "action": "none"},
                            # 4. Hızla öne doğru savurma ve FIRLATMA (Throw!)
                            {"pos": [pick_x - 0.1, pick_y - 0.3, pick_z + 0.35], "ori": via_ori, "seed_j1": math.pi/2, "action": "throw_mjolnir", "target_obj_bullet_id": item_bullet},
                            # 5. Fırlatma sonrası kolun havada savrulmanın devamını getirmesi (Follow through)
                            {"pos": [0.0, throw_y + 0.3, catch_z + 0.3], "ori": via_ori, "seed_j1": math.pi/2, "action": "none"},
                            # 6. Çekicin havada süzülüp durduğu noktaya (Catch point) yaklaşma
                            {"pos": [-0.70, throw_y, catch_z + 0.15], "ori": pick_ori, "seed_j1": math.pi, "action": "none"},
                            # 7. Çekici havada yeniden sapından yakalama!
                            {"pos": [-0.70, throw_y, catch_z], "ori": pick_ori, "seed_j1": math.pi, "action": "attach", "target_obj_bullet_id": item_bullet, "item_height": 0.05},
                            # 8. Yukarı kaldırma ve Hedef Masaya yönelme
                            {"pos": [0.0, -0.3, catch_z + 0.3], "ori": via_ori, "seed_j1": math.pi/2, "action": "none"},
                            {"pos": [place_x, place_y, place_z + 0.15], "ori": place_ori, "seed_j1": 0.0, "action": "none"},
                            # 9. Hedef masaya bırakma
                            {"pos": [place_x, place_y, place_z], "ori": place_ori, "seed_j1": 0.0, "action": "detach"},
                            # 10. Güvenli konuma çekilme
                            {"pos": [place_x, place_y, place_z + 0.2], "ori": place_ori, "seed_j1": 0.0, "action": "none"}
                        ]
                        asyncio.create_task(execute_trajectory(websocket, waypoints))
                    else:
                        # Fizik motorundan anlık konum ve boyutları çek
                        item_pos, item_quat = p.getBasePositionAndOrientation(item_bullet)
                        plat_pos, plat_quat = p.getBasePositionAndOrientation(platform_bullet)
                        
                        item_height = spawned_objects[item_id]["size"][2]
                        plat_height = spawned_objects[target_platform_id]["size"][2]
                        
                        # Yakalama ve bırakma açıları (Üstten dik yaklaşım, arkaya bükülmeyi önlemek için J1 tohumlamalı)
                        pick_ori = [0, -math.pi/2, math.pi]
                        place_ori = [0, -math.pi/2, 0.0]
                        
                        pick_seed_j1 = math.pi
                        place_seed_j1 = 0.0
                        
                        # Otomatik Waypoint Yörüngesi Oluşturuluyor
                        # Masalara çarpmaması için yukarıda ve ortada güvenli bir geçiş noktası (via point) ekliyoruz
                        via_ori = [0, -math.pi/2, math.pi/2]
                        safe_z = max(item_pos[2], plat_pos[2]) + approach_offset + 0.25 # Masalardan 25 cm daha yukarıda!
                        
                        pick_x = item_pos[0]
                        place_x = plat_pos[0] - 0.15 # Hedef masanın robota yakın olan iç kısmına bırak (kol maksimum erişimde gerilip yukarı bakmasın diye!)
                        place_y = plat_pos[1]
                        
                        waypoints = [
                            # 1. Kay Masasına Dönüş ve Yaklaşma (J1=180 yönünde, arkaya bükülmeden yukarıdan yaklaşım)
                            {"pos": [pick_x, item_pos[1], item_pos[2] + approach_offset + 0.15], "ori": pick_ori, "seed_j1": pick_seed_j1, "action": "none"},
                            # 2. Kavrama Noktası (Kutunun tam üst yüzeyi)
                            {"pos": [pick_x, item_pos[1], item_pos[2] + (item_height/2) + 0.002], "ori": pick_ori, "seed_j1": pick_seed_j1, "action": "attach", "target_obj_bullet_id": item_bullet, "item_height": item_height},
                            # 3. Yukarı Kaldırma (Lift)
                            {"pos": [pick_x, item_pos[1], item_pos[2] + approach_offset + 0.15], "ori": pick_ori, "seed_j1": pick_seed_j1, "action": "none"},
                            # 3.5 GÜVENLİ GEÇİŞ NOKTASI (Sadece J1 ekseninde dönerek yüksekten geçiş)
                            {"pos": [0.0, pick_x + 0.2, safe_z], "ori": via_ori, "seed_j1": math.pi/2, "action": "none"},
                            # 4. Hedef Masaya Dönüş (J1=0 yönünde Hedef masanın iç kısmına geçiş)
                            {"pos": [place_x, place_y, plat_pos[2] + (plat_height/2) + item_height + approach_offset + 0.15], "ori": place_ori, "seed_j1": place_seed_j1, "action": "none"},
                            # 5. Masaya Bırakma Noktası (Gripper Aç, masaya çok yakın seviyede bırak)
                            {"pos": [place_x, place_y, plat_pos[2] + (plat_height/2) + (item_height/2) + 0.002], "ori": place_ori, "seed_j1": place_seed_j1, "action": "detach"},
                            # 6. Yukarı Kaldırma ve Güvenli Bölgeye Çekilme
                            {"pos": [place_x, place_y, plat_pos[2] + (plat_height/2) + item_height + approach_offset + 0.1], "ori": place_ori, "seed_j1": place_seed_j1, "action": "none"}
                        ]
                        
                        # Hesaplanan sıralı hareket görevini arka planda koştur
                        asyncio.create_task(execute_trajectory(websocket, waypoints))

            # 7.5 Manuel Gizmo ve Manuel Programlama Mesajları
            elif msg_type == 'gizmo_move':
                target_pos = data.get('pos', [0.4, 0.0, 0.4])
                target_euler = data.get('ori', [0, -math.pi/2, 0])
                target_orn = p.getQuaternionFromEuler(target_euler)
                
                lower_limits = [p.getJointInfo(robotId, i)[8] for i in movable_joints]
                upper_limits = [p.getJointInfo(robotId, i)[9] for i in movable_joints]
                joint_ranges = [upper - lower for lower, upper in zip(lower_limits, upper_limits)]
                rest_poses = [0.0, 0.4, 0.0, 0.0, 0.0, 0.0]
                
                ik_angles = p.calculateInverseKinematics(
                    robotId, end_effector_index, target_pos, target_orn,
                    lowerLimits=lower_limits, upperLimits=upper_limits,
                    jointRanges=joint_ranges, restPoses=rest_poses,
                    maxNumIterations=200, residualThreshold=1e-4
                )
                set_robot_joint_angles(ik_angles)
                
                if active_gripper_constraint is not None:
                    for _ in range(5): p.stepSimulation()
                else:
                    p.stepSimulation()
                    
                await send_scene_data(websocket)
                
            elif msg_type == 'manual_attach':
                # En yakın dinamik nesneyi bul ve tut
                ls = p.getLinkState(robotId, end_effector_index)
                tcp_p = ls[0]
                
                closest_obj = None
                min_dist = 0.25 # 25 cm içindekileri tut
                for oid, oinfo in spawned_objects.items():
                    if oinfo["type"] == "kutu" or oinfo["type"] == "silindir":
                        bp, bq = p.getBasePositionAndOrientation(oinfo["bullet_id"])
                        dist = math.sqrt((tcp_p[0]-bp[0])**2 + (tcp_p[1]-bp[1])**2 + (tcp_p[2]-bp[2])**2)
                        if dist < min_dist:
                            min_dist = dist
                            closest_obj = oinfo
                            
                if closest_obj is not None and active_gripper_constraint is None:
                    item_h = closest_obj["size"][2]
                    active_gripper_constraint = p.createConstraint(
                        robotId, end_effector_index, closest_obj["bullet_id"], -1,
                        p.JOINT_FIXED, [0, 0, 0], [0.045, 0, 0], [0, 0, item_h/2 + 0.005]
                    )
                    print(f"[MANUEL PROGRAMLAMA] Nesne tutuldu: {closest_obj['type']}", flush=True)
                p.stepSimulation()
                await send_scene_data(websocket)
                
            elif msg_type == 'manual_detach':
                if active_gripper_constraint is not None:
                    p.removeConstraint(active_gripper_constraint)
                    active_gripper_constraint = None
                    print("[MANUEL PROGRAMLAMA] Nesne bırakıldı.", flush=True)
                for _ in range(10):
                    p.stepSimulation()
                await send_scene_data(websocket)
                
            elif msg_type == 'execute_manual_program':
                waypoints = data.get('waypoints', [])
                if waypoints:
                    print(f"[MANUEL PROGRAMLAMA] {len(waypoints)} adımlı yörünge çalıştırılıyor...", flush=True)
                    asyncio.create_task(execute_trajectory(websocket, waypoints))

            elif msg_type == 'load_advanced_scene':
                load_advanced_scene_objects()
                p.stepSimulation()
                await send_scene_data(websocket)
                
            elif msg_type == 'unload_advanced_scene':
                unload_advanced_scene_objects()
                p.stepSimulation()
                await send_scene_data(websocket)

            elif msg_type == 'generate_workspace_cloud':
                force_rebuild = data.get('force', False)
                cloud_file_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "workspace_cloud.json")
                if not force_rebuild and os.path.exists(cloud_file_path):
                    print("[BILGI] Çalışma Uzayı Bulutu önbellekten yükleniyor...", flush=True)
                    try:
                        with open(cloud_file_path, "r") as f:
                            saved_data = json.load(f)
                        await websocket.send(json.dumps({
                            'type': 'workspace_cloud_data',
                            'points': saved_data.get("points", [])
                        }))
                        continue
                    except: pass
                
                print("[BILGI] Çalışma Uzayı Bulutu (Reachability Point Cloud) Hesaplanıyor...", flush=True)
                current_angles = [p.getJointState(robotId, i)[0] for i in movable_joints]
                lower_limits = [p.getJointInfo(robotId, i)[8] for i in movable_joints]
                upper_limits = [p.getJointInfo(robotId, i)[9] for i in movable_joints]
                
                # NumPy olmadan saf Python ile aralık üretme helper'ı
                def linspace(start, stop, num):
                    if num == 1: return [start]
                    step = (stop - start) / (num - 1)
                    return [start + step * i for i in range(num)]
                
                # Görseldeki gibi muazzam sık (dense) bir tarama ağı
                j1_samples = linspace(lower_limits[0], upper_limits[0], 73)  # Her 5 derecede bir dilim
                j2_samples = linspace(lower_limits[1], upper_limits[1], 18)
                j3_samples = linspace(lower_limits[2], upper_limits[2], 18)
                
                valid_points = []
                for j1 in j1_samples:
                    for j2 in j2_samples:
                        for j3 in j3_samples:
                            # J4, J5, J6 bileğini sabit tutarak tam net dış kabuk (petal) görüntüsü elde ediyoruz
                            p.resetJointState(robotId, movable_joints[0], j1)
                            p.resetJointState(robotId, movable_joints[1], j2)
                            p.resetJointState(robotId, movable_joints[2], j3)
                            p.resetJointState(robotId, movable_joints[3], 0.0)
                            p.resetJointState(robotId, movable_joints[4], 0.0)
                            p.resetJointState(robotId, movable_joints[5], 0.0)
                            
                            # Önce FK ile konumu al, zemin altındaysa veya kaidenin tam içindeyse çarpışma testine bile sokma (Hızlandırma!)
                            tcp_pos = p.getLinkState(robotId, end_effector_index)[4]
                            if tcp_pos[2] < 0.05 or (abs(tcp_pos[0]) < 0.18 and abs(tcp_pos[1]) < 0.18 and tcp_pos[2] < 0.25):
                                continue
                                
                            p.performCollisionDetection()
                            if len(p.getContactPoints(robotId, robotId)) == 0:
                                valid_points.append(list(tcp_pos))
                
                set_robot_joint_angles(current_angles)
                with open(cloud_file_path, "w") as f:
                    json.dump({"points": valid_points}, f)
                    
                await websocket.send(json.dumps({
                    'type': 'workspace_cloud_data',
                    'points': valid_points
                }))
                print(f"[BILGI] Çalışma Uzayı Bulutu Tamamlandı! Toplam {len(valid_points)} nokta kaydedildi.", flush=True)

            elif msg_type == 'start_fenerbahce_mode':
                print("[BILGI] Fenerbahce Kanarya Modu Baslatiliyor...", flush=True)
                # FENERBAHÇE SİLÜET KONTUR ROTASI
                # Çizim düzlemi X = 0.55 (gövde çakışmasını önleyen, erişilebilir güvenli düzlem)
                cx = 0.55
                
                # Orijinal boyut ve dikey kaydırma fonksiyonu:
                # Y: ±0.18 m  |  Z: 0.28 - 0.58 m (Orijinal büyük ölçek)
                def sc(y, z):
                    return [y * 0.65, z * 0.75 + 0.22]

                # Chaikin's Corner Cutting Algoritması ile pürüzsüz kavisler oluştur
                def smooth(pts2d, iters=4):
                    pts = [pts2d[0]] + pts2d + [pts2d[-1]]
                    for _ in range(iters):
                        new_pts = []
                        for i in range(len(pts) - 1):
                            p0, p1 = pts[i], pts[i+1]
                            new_pts.append([0.75*p0[0]+0.25*p1[0], 0.75*p0[1]+0.25*p1[1]])
                            new_pts.append([0.25*p0[0]+0.75*p1[0], 0.25*p0[1]+0.75*p1[1]])
                        pts = new_pts
                    pts[0] = pts2d[0]
                    pts[-1] = pts2d[-1]
                    return pts

                # Keskin köşeler için doğrusal enterpolasyon (Gaga ve Kuyruk için)
                def linear(pts2d):
                    out = []
                    for i in range(len(pts2d) - 1):
                        p0, p1 = pts2d[i], pts2d[i+1]
                        for j in range(5):
                            t = j / 5.0
                            out.append([p0[0]+t*(p1[0]-p0[0]), p0[1]+t*(p1[1]-p0[1])])
                    out.append(pts2d[-1])
                    return out

                # Kanarya anatomik silüet noktaları (Orijinal main.py koordinatları)
                wing  = [sc( 0.25,0.25), sc( 0.10,0.30), sc( 0.02,0.35), sc( 0.05,0.45), sc( 0.00,0.50)]
                head  = [sc( 0.00,0.50), sc(-0.12,0.55), sc(-0.18,0.53)]
                beak  = [sc(-0.18,0.53), sc(-0.22,0.51), sc(-0.28,0.48), sc(-0.22,0.45)]
                belly = [sc(-0.22,0.45), sc(-0.15,0.35), sc( 0.00,0.25), sc( 0.15,0.28), sc( 0.22,0.25)]
                tail  = [sc( 0.22,0.25), sc( 0.30,0.10), sc( 0.25,0.18), sc( 0.34,0.12), sc( 0.28,0.22), sc( 0.25,0.28)]
                back  = [sc( 0.25,0.28), sc( 0.15,0.38), sc( 0.05,0.48), sc( 0.00,0.50)]

                path_2d = []
                path_2d.extend(smooth(wing))
                path_2d.extend(smooth(head)[1:])
                path_2d.extend(linear(beak)[1:])
                path_2d.extend(smooth(belly)[1:])
                path_2d.extend(linear(tail)[1:])
                path_2d.extend(smooth(back)[1:])

                # 3D koordinatlar: X sabit (çizim düzlemi), Y ve Z kuş koordinatları
                smooth_trajectory = [[cx, y, z] for y, z in path_2d]
                
                # Ekranda sarı renkte çizilmesi için ardışık çizgiler (line segments) oluştur
                line_segments = []
                for i in range(len(smooth_trajectory) - 1):
                    line_segments.append([smooth_trajectory[i], smooth_trajectory[i+1]])
                
                # Frontend'e çizgi verilerini gönder
                await websocket.send(json.dumps({
                    'type': 'fenerbahce_mode_start',
                    'line_segments': line_segments
                }))
                
                async def run_kanarya():
                    lower_limits = [p.getJointInfo(robotId, i)[8] for i in movable_joints]
                    upper_limits = [p.getJointInfo(robotId, i)[9] for i in movable_joints]
                    joint_ranges = [upper - lower for lower, upper in zip(lower_limits, upper_limits)]
                    
                    # ÖLÇÜM SONUCU: PyBullet testinde kanıtlandı:
                    # • Identity quaternion [0,0,0,1] → palm yerel X ekseni = dünya +X yönü (çizim düzlemine tam karşıdan dik)
                    # • Pitch=90° (0,0.7071,0,0.7071) → palm yerel X ekseni = dünya +Z yönü (YUKARI bakar — YANLIŞ!)
                    # TCP offset da palm yerel X'i boyunca olduğundan identity = doğru 90° dik bakış
                    perp_orientation = (0.0, 0.0, 0.0, 1.0)
                    TCP_OFFSET_X = 0.031  # metre: palm origin → gerçek flange ucu
                    
                    # Mevcut eklem açılarını al (başlangıç durumu)
                    current_angles = [p.getJointState(robotId, j)[0] for j in movable_joints]
                    current_ik_angles = list(current_angles)
                    
                    # IK çözümlerini önceden hesapla — ardışık tohumlama ile kinematik süreksizliği önle
                    canary_ik = []
                    print(f"[BILGI] {len(smooth_trajectory)} nokta için IK ön-hesaplama başlıyor...", flush=True)
                    for pt in smooth_trajectory:
                        for i, j in enumerate(movable_joints):
                            p.resetJointState(robotId, j, current_ik_angles[i])
                        # Palm'ı TCP ofsetiyle geri çek → aletin ucu tam hedef noktaya gelsin
                        ik_target = [pt[0] - TCP_OFFSET_X, pt[1], pt[2]]
                        ik_angles = p.calculateInverseKinematics(
                            robotId, end_effector_index, ik_target,
                            targetOrientation=perp_orientation,
                            lowerLimits=lower_limits, upperLimits=upper_limits,
                            jointRanges=joint_ranges, restPoses=current_ik_angles,
                            maxNumIterations=300, residualThreshold=1e-4
                        )
                        canary_ik.append(list(ik_angles[:6]))
                        current_ik_angles = list(ik_angles[:6])
                    print(f"[BILGI] IK hazır, hareket başlıyor ({len(canary_ik)} adım).", flush=True)
                    
                    # Robotu gerçek başlangıç konumuna geri al
                    for i, j in enumerate(movable_joints):
                        p.resetJointState(robotId, j, current_angles[i])
                    
                    # LEAD-IN: mevcut konum → kuşun ilk noktası (sinüzoidal yumuşatma)
                    lead_steps = 40
                    first_ik = canary_ik[0]
                    for step in range(1, lead_steps + 1):
                        t = step / lead_steps
                        t_smooth = 0.5 - 0.5 * math.cos(math.pi * t)
                        interp = [current_angles[i] + (first_ik[i] - current_angles[i]) * t_smooth for i in range(6)]
                        set_robot_joint_angles(interp)
                        await asyncio.sleep(0.02)
                    
                    # ASIL KANARYA ROTASI: G-kodundan gelen her noktayı sırayla oynat
                    for ik_pos in canary_ik:
                        set_robot_joint_angles(ik_pos)
                        await asyncio.sleep(0.025)
                    
                    await asyncio.sleep(3.0)
                    
                    # LEAD-OUT: bitiş konumundan varsayılan duruma sinüzoidal yumuşak dönüş
                    end_angles = canary_ik[-1]
                    default_angles = [0.0, 0.4, 0.0, 0.0, 0.0, 0.0]
                    for step in range(1, lead_steps + 1):
                        t = step / lead_steps
                        t_smooth = 0.5 - 0.5 * math.cos(math.pi * t)
                        interp = [end_angles[i] + (default_angles[i] - end_angles[i]) * t_smooth for i in range(6)]
                        set_robot_joint_angles(interp)
                        await asyncio.sleep(0.02)
                    
                    if websocket in connected_clients:
                        try: await websocket.send(json.dumps({'type': 'fenerbahce_mode_end'}))
                        except: pass
                    print("[BILGI] Fenerbahce Modu Tamamlandi, Default Duruma Donuldu.", flush=True)

                asyncio.create_task(run_kanarya())

            # 8. Backend Yeniden Başlatma / Sıfırlama
            elif msg_type == 'restart_backend' or msg_type == 'reset_simulation':
                print("\n[BILGI] Simülasyon Sifirlaniyor...", flush=True)
                if active_gripper_constraint is not None:
                    try: p.removeConstraint(active_gripper_constraint)
                    except: pass
                    active_gripper_constraint = None
                
                # Robot eklemlerini sıfırla
                set_robot_joint_angles([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
                
                # Kutuyu başlangıç konumuna al
                if "workpiece_box" in spawned_objects:
                    p.resetBasePositionAndOrientation(spawned_objects["workpiece_box"]["bullet_id"], [-0.55, 0.0, 0.405], [0, 0, 0, 1])
                
                # Thor çekicini masadaki ilk konumuna al
                if "thor_hammer_uzay" in spawned_objects:
                    hb = spawned_objects["thor_hammer_uzay"]["bullet_id"]
                    hammer_quat = p.getQuaternionFromEuler([0, math.pi/2, 0])
                    p.resetBasePositionAndOrientation(hb, [-0.70, 0.15, 0.42], hammer_quat)
                    global hammer_space_constraint
                    if hammer_space_constraint is None:
                        hammer_space_constraint = p.createConstraint(hb, -1, -1, -1, p.JOINT_FIXED, [0, 0, 0], [0, 0, 0], [-0.70, 0.15, 0.42], hammer_quat)
                
                p.stepSimulation()
                await send_scene_data(websocket)

    except websockets.exceptions.ConnectionClosed:
        print("Web Arayuzu Baglantisi Kesildi.")
    finally:
        connected_clients.discard(websocket)


def start_http_server():
    base_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    PORT = 8000
    Handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=base_path)
    
    class ReusableTCPServer(socketserver.TCPServer):
        allow_reuse_address = True

    try:
        with ReusableTCPServer(("127.0.0.1", PORT), Handler) as httpd:
            print(f"\n==================================================================", flush=True)
            print(f"UYGULAMA HAZIR! Tarayicinizdan su linke gidebilirsiniz:", flush=True)
            print(f"--> http://127.0.0.1:{PORT}/web_poc/index.html", flush=True)
            print(f"==================================================================\n", flush=True)
            httpd.serve_forever()
    except Exception as e:
        print(f"HTTP Sunucusu baslatilamadi (Port {PORT} kullanimda olabilir): {e}")

async def physics_loop():
    """Arka planda 24/7 kesintisiz fizik motorunu çalıştıran ve tüm bağlı istemcilere yayın yapan döngü"""
    while True:
        p.stepSimulation()
        if connected_clients:
            for ws in list(connected_clients):
                try:
                    await send_scene_data(ws)
                except:
                    pass
        await asyncio.sleep(0.015) # ~66 FPS fizik simülasyonu

async def main():
    # HTTP sunucusunu arkaplan thread'inde başlatıyoruz
    http_thread = threading.Thread(target=start_http_server, daemon=True)
    http_thread.start()

    # Arka planda 24/7 kesintisiz fizik döngüsünü başlat
    asyncio.create_task(physics_loop())

    print("WebSocket Sunucusu Baslatiliyor: ws://localhost:8765")
    async with websockets.serve(handler, "localhost", 8765):
        await asyncio.Future()

# Dinamik Nesne Havuzu (Arayüzden eklenen her şey burada tutulacak)
spawned_objects = {}
object_counter = 0
hammer_space_constraint = None
hammer_id = None

def load_advanced_scene_objects():
    global spawned_objects, active_gripper_constraint, hammer_space_constraint, hammer_id
    if "src_table_top" in spawned_objects: return
    print("[BILGI] Gelişmiş Mod Sahnesi Yükleniyor (Masalar, Kutu, Thor Çekici)...", flush=True)
    
    # --- Kaynak Masa ---
    src_table_top_id = create_box_body(half_extents=[0.22, 0.18, 0.018], position=[-0.70, 0.0, 0.332], mass=0, color=[0.45, 0.32, 0.18, 1])
    src_legs = {}
    leg_names = ["fl", "fr", "bl", "br"]
    for idx, (lx, ly) in enumerate([(-0.18, -0.14), (-0.18, 0.14), (0.18, -0.14), (0.18, 0.14)]):
        lid = create_box_body(half_extents=[0.025, 0.025, 0.158], position=[-0.70 + lx, ly, 0.158], mass=0, color=[0.38, 0.26, 0.13, 1])
        src_legs[f"src_leg_{leg_names[idx]}"] = (lid, [-0.70 + lx, ly, 0.158])
        
    # --- Hedef Masa ---
    dst_table_top_id = create_box_body(half_extents=[0.22, 0.18, 0.018], position=[0.70, 0.0, 0.332], mass=0, color=[0.45, 0.32, 0.18, 1])
    dst_legs = {}
    for idx, (lx, ly) in enumerate([(-0.18, -0.14), (-0.18, 0.14), (0.18, -0.14), (0.18, 0.14)]):
        lid = create_box_body(half_extents=[0.025, 0.025, 0.158], position=[0.70 + lx, ly, 0.158], mass=0, color=[0.38, 0.26, 0.13, 1])
        dst_legs[f"dst_leg_{leg_names[idx]}"] = (lid, [0.70 + lx, ly, 0.158])
        
    # --- Taşınacak Kutu ---
    box_id = create_box_body(half_extents=[0.055, 0.055, 0.055], position=[-0.55, 0.0, 0.405], mass=1.0, color=[0.95, 0.55, 0.1, 1])
    
    # --- Thor'un Çekici ---
    mesh_path = os.path.abspath(os.path.join(os.path.dirname(os.path.dirname(__file__)), "thor hammer", "thor_hammer_clean.obj"))
    hammer_visual = p.createVisualShape(p.GEOM_MESH, fileName=mesh_path, meshScale=[0.035, 0.035, 0.035], rgbaColor=[0.4, 0.4, 0.5, 1.0])
    hammer_collision = p.createCollisionShape(p.GEOM_MESH, fileName=mesh_path, meshScale=[0.035, 0.035, 0.035])
    hammer_quat = p.getQuaternionFromEuler([0, math.pi/2, 0])
    hammer_id = p.createMultiBody(baseMass=1.0, baseCollisionShapeIndex=hammer_collision, baseVisualShapeIndex=hammer_visual, basePosition=[-0.70, 0.15, 0.42], baseOrientation=hammer_quat)
    hammer_space_constraint = p.createConstraint(hammer_id, -1, -1, -1, p.JOINT_FIXED, [0, 0, 0], [0, 0, 0], [-0.70, 0.15, 0.42], hammer_quat)
    
    spawned_objects["workpiece_box"] = {"bullet_id": box_id, "type": "kutu", "pos": [-0.55, 0.0, 0.405], "ori": [0, 0, 0], "size": [0.11, 0.11, 0.11], "color": [0.95, 0.55, 0.1, 1.0]}
    spawned_objects["thor_hammer_uzay"] = {"bullet_id": hammer_id, "type": "thor_hammer", "pos": [-0.70, 0.15, 0.42], "ori": [0, math.pi/2, 0], "size": [0.035, 0.035, 0.035], "color": [0.4, 0.4, 0.5, 1.0]}
    spawned_objects["src_table_top"] = {"bullet_id": src_table_top_id, "type": "masa", "pos": [-0.70, 0.0, 0.332], "ori": [0, 0, 0], "size": [0.44, 0.36, 0.036], "color": [0.45, 0.32, 0.18, 1.0]}
    spawned_objects["dst_table_top"] = {"bullet_id": dst_table_top_id, "type": "masa", "pos": [0.70, 0.0, 0.332], "ori": [0, 0, 0], "size": [0.44, 0.36, 0.036], "color": [0.45, 0.32, 0.18, 1.0]}
    
    for leg_id, (lid, lpos) in src_legs.items():
        spawned_objects[leg_id] = {"bullet_id": lid, "type": "ayak", "pos": lpos, "ori": [0, 0, 0], "size": [0.05, 0.05, 0.316], "color": [0.38, 0.26, 0.13, 1.0]}
    for leg_id, (lid, lpos) in dst_legs.items():
        spawned_objects[leg_id] = {"bullet_id": lid, "type": "ayak", "pos": lpos, "ori": [0, 0, 0], "size": [0.05, 0.05, 0.316], "color": [0.38, 0.26, 0.13, 1.0]}

def unload_advanced_scene_objects():
    global spawned_objects, active_gripper_constraint, hammer_space_constraint, hammer_id
    print("[BILGI] Gelişmiş Mod Sahnesi Temizleniyor (Sade Moda Geçiş)...", flush=True)
    if active_gripper_constraint is not None:
        try: p.removeConstraint(active_gripper_constraint)
        except: pass
        active_gripper_constraint = None
    if hammer_space_constraint is not None:
        try: p.removeConstraint(hammer_space_constraint)
        except: pass
        hammer_space_constraint = None
        
    for oid, oinfo in list(spawned_objects.items()):
        try: p.removeBody(oinfo["bullet_id"])
        except: pass
    spawned_objects.clear()
    hammer_id = None
object_counter = 0
active_gripper_constraint = None

def create_primitive_shape(shape_type, size, color):
    """PyBullet içinde dinamik görsel ve fiziksel ilkel nesneler yaratır"""
    visual_id = -1
    collision_id = -1
    
    if shape_type == "masa":
        visual_id = p.createVisualShape(p.GEOM_BOX, halfExtents=[size[0]/2, size[1]/2, size[2]/2], rgbaColor=color)
        collision_id = p.createCollisionShape(p.GEOM_BOX, halfExtents=[size[0]/2, size[1]/2, size[2]/2])
        mass = 0 # Masalar statik/sabit kalmalı
    elif shape_type == "kutu":
        visual_id = p.createVisualShape(p.GEOM_BOX, halfExtents=[size[0]/2, size[1]/2, size[2]/2], rgbaColor=color)
        collision_id = p.createCollisionShape(p.GEOM_BOX, halfExtents=[size[0]/2, size[1]/2, size[2]/2])
        mass = 1.0 # İş parçası kutu dinamik (fiziksel)
    elif shape_type == "silindir":
        visual_id = p.createVisualShape(p.GEOM_CYLINDER, radius=size[0], length=size[1], rgbaColor=color)
        collision_id = p.createCollisionShape(p.GEOM_CYLINDER, radius=size[0], length=size[1])
        mass = 2.0
    elif shape_type == "thor_hammer":
        mesh_path = os.path.abspath(os.path.join(os.path.dirname(os.path.dirname(__file__)), "thor hammer", "thor_hammer_clean.obj"))
        visual_id = p.createVisualShape(p.GEOM_MESH, fileName=mesh_path, meshScale=[size[0], size[0], size[0]], rgbaColor=color)
        collision_id = p.createCollisionShape(p.GEOM_MESH, fileName=mesh_path, meshScale=[size[0], size[0], size[0]])
        mass = 5.0 # Mjolnir ağırdır!
        
    body_id = p.createMultiBody(baseMass=mass, baseCollisionShapeIndex=collision_id, baseVisualShapeIndex=visual_id)
    return body_id

async def send_scene_data(websocket):
    """Robot ve dinamik olarak eklenmiş tüm nesnelerin durumunu frontend'e basar"""
    global spawned_objects
    joint_angles = [p.getJointState(robotId, i)[0] for i in movable_joints]
    
    link_state = p.getLinkState(robotId, end_effector_index)
    tcp_pos = link_state[0]
    tcp_ori = p.getEulerFromQuaternion(link_state[1])
    
    objects_data = {}
    for obj_id, obj_info in list(spawned_objects.items()):
        try:
            pos, ori_quat = p.getBasePositionAndOrientation(obj_info["bullet_id"])
            ori_euler = p.getEulerFromQuaternion(ori_quat)
            objects_data[obj_id] = {
                "type": obj_info["type"],
                "position": list(pos),
                "rotation": list(ori_euler),
                "quaternion": list(ori_quat),
                "size": obj_info["size"],
                "color": obj_info["color"]
            }
        except:
            pass

    data = {
        "joint_angles": joint_angles,
        "tcp_position": list(tcp_pos),
        "tcp_rotation": list(tcp_ori),
        "objects": objects_data
    }
    await websocket.send(json.dumps(data))

async def execute_trajectory(websocket, waypoints):
    """Gönderilen hedef noktalar dizisini yumuşak adımlarla icra eder"""
    global active_gripper_constraint, hammer_space_constraint, hammer_id
    steps = 30
    if websocket in connected_clients:
        try: await websocket.send(json.dumps({'type': 'start_trajectory_trail', 'color': '#10b981'}))
        except: pass
    
    for wp in waypoints:
        target_pos = wp["pos"]
        target_ori = p.getQuaternionFromEuler(wp["ori"])
        action = wp.get("action", "none")
        target_obj_bullet_id = wp.get("target_obj_bullet_id", None)
        
        current_joints = [p.getJointState(robotId, i)[0] for i in movable_joints]
        lower_limits = [p.getJointInfo(robotId, i)[8] for i in movable_joints]
        upper_limits = [p.getJointInfo(robotId, i)[9] for i in movable_joints]
        joint_ranges = [upper - lower for lower, upper in zip(lower_limits, upper_limits)]
        rest_poses = [0.0, 0.4, 0.0, 0.0, 0.0, 0.0]
        
        seed_j1 = wp.get("seed_j1", None)
        if seed_j1 is not None:
            # IK'nın ters bükülmesini (elbow-down/flip) engellemek için J1'i gitmesi gereken yöne tohumla
            p.resetJointState(robotId, movable_joints[0], seed_j1)
            
        ik_joints = p.calculateInverseKinematics(
            robotId, end_effector_index, target_pos, target_ori,
            lowerLimits=lower_limits, upperLimits=upper_limits,
            jointRanges=joint_ranges, restPoses=rest_poses,
            maxNumIterations=200, residualThreshold=1e-4
        )
        
        if seed_j1 is not None:
            # Tohumlamayı geri al ki animasyon current_joints'ten doğal başlasın
            p.resetJointState(robotId, movable_joints[0], current_joints[0])
        
        for step in range(1, steps + 1):
            ratio = step / steps
            step_angles = []
            for i, joint_idx in enumerate(movable_joints):
                interpolated_angle = current_joints[i] + (ik_joints[i] - current_joints[i]) * ratio
                step_angles.append(interpolated_angle)
            set_robot_joint_angles(step_angles)
            await asyncio.sleep(0.02)
            
        if action == "attach" and target_obj_bullet_id is not None:
            item_h = wp.get("item_height", 0.11)
            if active_gripper_constraint is None:
                if hammer_space_constraint is not None and target_obj_bullet_id == hammer_id:
                    try: p.removeConstraint(hammer_space_constraint)
                    except: pass
                    hammer_space_constraint = None
                    
                active_gripper_constraint = p.createConstraint(
                    robotId, end_effector_index, target_obj_bullet_id, -1,
                    p.JOINT_FIXED, [0, 0, 0], [0.045, 0, 0], [0, 0, item_h/2 + 0.005]
                )
        elif action == "throw_mjolnir" and target_obj_bullet_id is not None:
            if active_gripper_constraint is not None:
                try: p.removeConstraint(active_gripper_constraint)
                except: pass
                active_gripper_constraint = None
                
            # Çekice muazzam bir fırlatma hızı (linear & angular velocity) veriyoruz!
            p.resetBaseVelocity(target_obj_bullet_id, linearVelocity=[0.0, -4.0, 4.5], angularVelocity=[5.0, 0.0, 0.0])
            print("[SCI-FI CHOREOGRAPHY] Mjolnir Fırlatıldı!!! Havada uçuyor...", flush=True)
            
            # Havada uçuşu izlemek için 1.2 saniye boyunca fizik simülasyonunu devam ettir
            for _ in range(60):
                await asyncio.sleep(0.02)
                
            # Uçuşun sonunda çekici havada yakalama noktasında (-0.70, -1.5, 0.75) dondur ve askıya al!
            hammer_quat = p.getQuaternionFromEuler([0, math.pi/2, 0])
            p.resetBasePositionAndOrientation(target_obj_bullet_id, [-0.70, -1.5, 0.75], hammer_quat)
            p.resetBaseVelocity(target_obj_bullet_id, [0,0,0], [0,0,0])
            if hammer_space_constraint is None:
                hammer_space_constraint = p.createConstraint(target_obj_bullet_id, -1, -1, -1, p.JOINT_FIXED, [0, 0, 0], [0, 0, 0], [-0.70, -1.5, 0.75], hammer_quat)
            print("[SCI-FI CHOREOGRAPHY] Mjolnir havada yakalama noktasında sabitlendi! Robot yakalamaya gidiyor...", flush=True)
        elif action == "detach":
            if active_gripper_constraint is not None:
                p.removeConstraint(active_gripper_constraint)
                active_gripper_constraint = None
                await asyncio.sleep(0.1)

    if websocket in connected_clients:
        try: await websocket.send(json.dumps({'type': 'stop_trajectory_trail'}))
        except: pass


if __name__ == "__main__":
    asyncio.run(main())

