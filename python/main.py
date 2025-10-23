import numpy as np
import open3d as o3d

from Mech.Stewart import StewartPlatform
from Tool.KeyboardController import KeyboardController


def run_interactive_visualization():
    platform = StewartPlatform()

    vis = o3d.visualization.VisualizerWithKeyCallback()
    vis.create_window(window_name='Stewart Platform - 3D可视化控制', width=1400, height=900)

    # 创建键盘控制器
    keyboard_controller = KeyboardController(platform, vis)

    # 初始添加几何体
    keyboard_controller.add_initial_geometries()

    print("=" * 70)
    print("Stewart Platform - 3D可视化控制")
    print("=" * 70)
    print("🎮 键盘控制说明:")
    print("↑/↓    : 前/后移动 (Y轴)")
    print("←/→    : 左/右移动 (X轴)")
    print("W/S    : 上/下移动 (Z轴)")
    print("A/Z    : 增加/减少 Roll (绕X轴旋转)")
    print("X/C    : 增加/减少 Pitch (绕Y轴旋转)")
    print("V/B    : 增加/减少 Yaw (绕Z轴旋转)")
    print("1/2/3  : 切换视角 (侧视/前视/俯视)")
    print("空格键  : 重置位置")
    print("=" * 70)
    print("💡 现在画面应该可以正常更新了！")
    print("=" * 70)

    initial_legs, _ = platform.inverse_kinematics(platform.platform_pose)
    print(f"初始腿长: {[f'{l:.1f}' for l in initial_legs]}")

    vis.run()
    vis.destroy_window()


if __name__ == "__main__":
    run_interactive_visualization()