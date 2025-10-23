import numpy as np
import open3d as o3d


class KeyboardController:
    def __init__(self, platform, vis):
        self.platform = platform
        self.vis = vis
        self.move_step = 5
        self.rotate_step = 0.05
        self.current_view = "side"

        self.register_callbacks()
        self.setup_camera("side")  # 初始设置为侧视角

    def register_callbacks(self):
        # 平移控制
        self.vis.register_key_callback(265, self.move_forward)  # 上箭头
        self.vis.register_key_callback(264, self.move_backward)  # 下箭头
        self.vis.register_key_callback(263, self.move_left)  # 左箭头
        self.vis.register_key_callback(262, self.move_right)  # 右箭头
        self.vis.register_key_callback(87, self.move_up)  # W
        self.vis.register_key_callback(83, self.move_down)  # S

        # 旋转控制
        self.vis.register_key_callback(65, self.rotate_roll_plus)  # A
        self.vis.register_key_callback(90, self.rotate_roll_minus)  # Z
        self.vis.register_key_callback(88, self.rotate_pitch_plus)  # X
        self.vis.register_key_callback(67, self.rotate_pitch_minus)  # C
        self.vis.register_key_callback(86, self.rotate_yaw_plus)  # V
        self.vis.register_key_callback(66, self.rotate_yaw_minus)  # B

        # 视角切换
        self.vis.register_key_callback(49, self.switch_view_side)  # 1 - 侧视角
        self.vis.register_key_callback(50, self.switch_view_front)  # 2 - 前视角
        self.vis.register_key_callback(51, self.switch_view_top)  # 3 - 俯视角

        # 重置
        self.vis.register_key_callback(32, self.reset_position)  # 空格键

    def setup_camera(self, view_type="side"):
        """设置相机视角"""
        ctr = self.vis.get_view_control()

        if view_type == "side":
            # 左侧视角 - 最佳观看角度
            ctr.set_front([-1, -0.5, -0.3])
            ctr.set_lookat([0, 0, 80])
            ctr.set_up([0, 0, 1])
            ctr.set_zoom(0.7)
            self.current_view = "side"
            print("📷 视角: 侧视角")

        elif view_type == "front":
            # 正前方视角
            ctr.set_front([0, -1, -0.3])
            ctr.set_lookat([0, 0, 80])
            ctr.set_up([0, 0, 1])
            ctr.set_zoom(0.8)
            self.current_view = "front"
            print("📷 视角: 正前视角")

        elif view_type == "top":
            # 俯视视角
            ctr.set_front([0, 0, -1])
            ctr.set_lookat([0, 0, 80])
            ctr.set_up([0, -1, 0])
            ctr.set_zoom(0.5)
            self.current_view = "top"
            print("📷 视角: 俯视角")

    def add_initial_geometries(self):
        """初始添加几何体"""
        geometries = self.platform.create_visualization_geometries()
        for geometry in geometries:
            self.vis.add_geometry(geometry)

    def update_visualization(self):
        """完全重新添加所有几何体来更新可视化"""
        # 清除所有几何体
        self.vis.clear_geometries()

        # 重新添加所有几何体
        geometries = [self.platform.coordinate_frame, self.platform.base_mesh, self.platform.platform_mesh]
        geometries.extend(self.platform.leg_cylinders)

        for geometry in geometries:
            self.vis.add_geometry(geometry)

        # 重新设置相机
        self.setup_camera(self.current_view)

        self.vis.poll_events()
        self.vis.update_renderer()

    def move_forward(self, vis):
        leg_lengths = self.platform.move_platform(dy=self.move_step)
        print(f"↑ 向前移动 - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def move_backward(self, vis):
        leg_lengths = self.platform.move_platform(dy=-self.move_step)
        print(f"↓ 向后移动 - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def move_left(self, vis):
        leg_lengths = self.platform.move_platform(dx=-self.move_step)
        print(f"← 向左移动 - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def move_right(self, vis):
        leg_lengths = self.platform.move_platform(dx=self.move_step)
        print(f"→ 向右移动 - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def move_up(self, vis):
        leg_lengths = self.platform.move_platform(dz=self.move_step)
        print(f"W 向上移动 - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def move_down(self, vis):
        leg_lengths = self.platform.move_platform(dz=-self.move_step)
        print(f"S 向下移动 - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def rotate_roll_plus(self, vis):
        leg_lengths = self.platform.move_platform(droll=self.rotate_step)
        print(f"A 增加Roll - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def rotate_roll_minus(self, vis):
        leg_lengths = self.platform.move_platform(droll=-self.rotate_step)
        print(f"Z 减少Roll - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def rotate_pitch_plus(self, vis):
        leg_lengths = self.platform.move_platform(dpitch=self.rotate_step)
        print(f"X 增加Pitch - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def rotate_pitch_minus(self, vis):
        leg_lengths = self.platform.move_platform(dpitch=-self.rotate_step)
        print(f"C 减少Pitch - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def rotate_yaw_plus(self, vis):
        leg_lengths = self.platform.move_platform(dyaw=self.rotate_step)
        print(f"V 增加Yaw - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def rotate_yaw_minus(self, vis):
        leg_lengths = self.platform.move_platform(dyaw=-self.rotate_step)
        print(f"B 减少Yaw - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()

    def switch_view_side(self, vis):
        self.setup_camera("side")
        self.update_visualization()

    def switch_view_front(self, vis):
        self.setup_camera("front")
        self.update_visualization()

    def switch_view_top(self, vis):
        self.setup_camera("top")
        self.update_visualization()

    def reset_position(self, vis):
        self.platform.platform_pose = np.array([0, 0, self.platform.leg_length, 0, 0, 0])
        self.platform.update_platform_geometry()
        leg_lengths, _ = self.platform.inverse_kinematics(self.platform.platform_pose)
        print(f"空格键 重置位置 - 腿长: {[f'{l:.1f}' for l in leg_lengths]}")
        self.update_visualization()