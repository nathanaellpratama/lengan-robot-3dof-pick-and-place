"""Tambahkan lantai ke planning scene MoveIt (sekali saat start), lalu selesai.

Lantai = kotak 2 x 2 x 0.1 m dengan permukaan atas di z = 0 (frame world). Pelat alas base_link
memang menempel di lantai, jadi pasangan base_link-lantai diizinkan di ACM (allowed collision
matrix); link lain tetap dicek terhadap lantai. Kolom (link1, base_link) adalah link robot
sendiri, jadi dicek oleh pemeriksaan self-collision MoveIt (lihat SRDF), tanpa objek tambahan.
"""
from __future__ import annotations

import rclpy
from lengan_kinematika import skala as SK
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry, CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

NAMA = 'lantai'
DIIZINKAN = ('base_link',)


def acm_dengan_lantai(acm):
    """Tambah entri lantai ke ACM; hanya pasangan dengan DIIZINKAN yang diizinkan."""
    if NAMA in acm.entry_names:
        return acm
    for nama, baris in zip(acm.entry_names, acm.entry_values):
        baris.enabled.append(nama in DIIZINKAN)
    acm.entry_names.append(NAMA)
    acm.entry_values.append(AllowedCollisionEntry(
        enabled=[n in DIIZINKAN for n in acm.entry_names[:-1]] + [False]))
    return acm


def main():
    rclpy.init()
    node = Node('lantai_planning_scene')
    get = node.create_client(GetPlanningScene, '/get_planning_scene')
    apply = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    for c in (get, apply):
        while not c.wait_for_service(timeout_sec=2.0):
            node.get_logger().info(f'menunggu {c.srv_name} ...')
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    f = get.call_async(req)
    rclpy.spin_until_future_complete(node, f)
    acm = acm_dengan_lantai(f.result().scene.allowed_collision_matrix)

    obj = CollisionObject()
    obj.header.frame_id = 'world'
    obj.id = NAMA
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[SK.panjang(2.0), SK.panjang(2.0), SK.panjang(0.1)])]
    pose = Pose()
    pose.position.z = SK.panjang(-0.05)
    pose.orientation.w = 1.0
    obj.primitive_poses = [pose]
    obj.operation = CollisionObject.ADD

    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [obj]
    scene.allowed_collision_matrix = acm
    f = apply.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, f)
    ok = f.result().success
    node.get_logger().info(f'lantai ditambahkan ke planning scene: {ok}')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1
