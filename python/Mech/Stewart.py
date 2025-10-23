import numpy as np
import open3d as o3d
import copy


class StewartPlatform:
    def __init__(self, base_radius=100, platform_radius=70, leg_length=150):
        self.base_radius = base_radius
        self.platform_radius = platform_radius
        self.leg_length = leg_length

        self.base_points = self.calculate_base_points()
        self.platform_points = self.calculate_platform_points()
        self.platform_pose = np.array([0, 0, leg_length, 0, 0, 0])

        # 可视化几何体
        self.coordinate_frame = None
        self.base_mesh = None
        self.platform_mesh = None
        self.leg_cylinders = []

    def calculate_base_points(self):
        points = []
        for i in range(6):
            angle = np.pi / 3 * i - np.pi / 6
            x = self.base_radius * np.cos(angle)
            y = self.base_radius * np.sin(angle)
            points.append([x, y, 0])
        return np.array(points)

    def calculate_platform_points(self):
        points = []
        for i in range(6):
            angle = np.pi / 3 * i
            x = self.platform_radius * np.cos(angle)
            y = self.platform_radius * np.sin(angle)
            points.append([x, y, 0])
        return np.array(points)

    def rotation_matrix(self, roll, pitch, yaw):
        R_x = np.array([[1, 0, 0],
                        [0, np.cos(roll), -np.sin(roll)],
                        [0, np.sin(roll), np.cos(roll)]])

        R_y = np.array([[np.cos(pitch), 0, np.sin(pitch)],
                        [0, 1, 0],
                        [-np.sin(pitch), 0, np.cos(pitch)]])

        R_z = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                        [np.sin(yaw), np.cos(yaw), 0],
                        [0, 0, 1]])

        return R_z @ R_y @ R_x

    def inverse_kinematics(self, pose):
        x, y, z, roll, pitch, yaw = pose
        R = self.rotation_matrix(roll, pitch, yaw)
        T = np.array([x, y, z])
        platform_points_global = (R @ self.platform_points.T).T + T
        leg_vectors = platform_points_global - self.base_points
        leg_lengths = np.linalg.norm(leg_vectors, axis=1)
        return leg_lengths, platform_points_global

    def create_base_mesh(self):
        base_mesh = o3d.geometry.TriangleMesh.create_cylinder(radius=self.base_radius * 1.1, height=5)
        base_mesh.compute_vertex_normals()
        base_mesh.paint_uniform_color([0.3, 0.3, 0.3])
        base_mesh.translate([0, 0, -2.5])

        for i, point in enumerate(self.base_points):
            sphere = o3d.geometry.TriangleMesh.create_sphere(radius=3)
            sphere.compute_vertex_normals()
            sphere.paint_uniform_color([1, 0, 0])
            sphere.translate(point)
            base_mesh += sphere

        return base_mesh

    def create_platform_mesh(self):
        platform_mesh = o3d.geometry.TriangleMesh.create_cylinder(radius=self.platform_radius * 0.8, height=8)
        platform_mesh.compute_vertex_normals()
        platform_mesh.paint_uniform_color([0, 0.4, 0.8])

        for i, point in enumerate(self.platform_points):
            sphere = o3d.geometry.TriangleMesh.create_sphere(radius=3)
            sphere.compute_vertex_normals()
            sphere.paint_uniform_color([0, 1, 0])
            sphere.translate(point)
            platform_mesh += sphere

        return platform_mesh

    def create_leg_cylinders(self, leg_lengths, platform_points_global):
        cylinders = []
        for i in range(6):
            base_point = self.base_points[i]
            platform_point = platform_points_global[i]

            direction = platform_point - base_point
            length = np.linalg.norm(direction)

            if length > 0:
                direction = direction / length
                cylinder = o3d.geometry.TriangleMesh.create_cylinder(radius=2, height=length)
                cylinder.compute_vertex_normals()

                normalized_length = (length - 120) / 60
                normalized_length = max(0, min(1, normalized_length))
                color = [normalized_length, 1 - normalized_length, 0]
                cylinder.paint_uniform_color(color)

                z_axis = np.array([0, 0, 1])
                rotation_axis = np.cross(z_axis, direction)
                rotation_axis_norm = np.linalg.norm(rotation_axis)

                if rotation_axis_norm > 1e-6:
                    rotation_axis = rotation_axis / rotation_axis_norm
                    rotation_angle = np.arccos(np.clip(np.dot(z_axis, direction), -1, 1))
                    rotation_matrix = o3d.geometry.get_rotation_matrix_from_axis_angle(rotation_axis * rotation_angle)
                    cylinder.rotate(rotation_matrix)

                center = (base_point + platform_point) / 2
                cylinder.translate(center)
                cylinders.append(cylinder)

        return cylinders

    def create_visualization_geometries(self):
        self.coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=30, origin=[0, 0, 0])
        self.base_mesh = self.create_base_mesh()
        self.platform_mesh = self.create_platform_mesh()
        self.update_platform_geometry()

        geometries = [self.coordinate_frame, self.base_mesh, self.platform_mesh]
        geometries.extend(self.leg_cylinders)

        return geometries

    def update_platform_geometry(self):
        x, y, z, roll, pitch, yaw = self.platform_pose
        leg_lengths, platform_points_global = self.inverse_kinematics(self.platform_pose)

        # 重新创建平台几何体
        self.platform_mesh = self.create_platform_mesh()
        R = self.rotation_matrix(roll, pitch, yaw)
        self.platform_mesh.rotate(R, center=(0, 0, 0))
        self.platform_mesh.translate((x, y, z))

        # 重新创建腿几何体
        self.leg_cylinders = self.create_leg_cylinders(leg_lengths, platform_points_global)

    def move_platform(self, dx=0, dy=0, dz=0, droll=0, dpitch=0, dyaw=0):
        """移动平台"""
        self.platform_pose[0] += dx  # X
        self.platform_pose[1] += dy  # Y
        self.platform_pose[2] += dz  # Z
        self.platform_pose[3] += droll  # Roll
        self.platform_pose[4] += dpitch  # Pitch
        self.platform_pose[5] += dyaw  # Yaw

        # 更新几何体
        self.update_platform_geometry()

        # 计算当前腿长
        leg_lengths, _ = self.inverse_kinematics(self.platform_pose)
        return leg_lengths