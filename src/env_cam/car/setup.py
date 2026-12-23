import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'env_cam_car'

# 【車上】的 ROS 2 package。樹莓派的程式在 ../pi (不是 ROS package), 主電腦的工具在 ../main_pc,
# 三邊共用的設定檔在 ../config。
setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='liangh',
    maintainer_email='selenahuang0218@gmail.com',
    description='實體環境相機 (車上): UDP 框 <-> ROS 轉接 + 錄資料工具',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            # 樹莓派的框 (UDP) -> /env_cam_i/car_bbox; /fusion_loc/odom -> 樹莓派 (ROI 用)
            'env_cam_bridge = env_cam_car.bridge_node:main',
            # 錄參考位姿 + 車框 -> jsonl (自動標注 / fit_car_model.py 用)
            'env_cam_record = env_cam_car.record_node:main',
            # 車停在標記點上, 量它在地圖裡的位置
            'env_cam_capture_pose = env_cam_car.capture_pose:main',
        ],
    },
)
