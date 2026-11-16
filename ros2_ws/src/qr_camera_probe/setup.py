from setuptools import setup

package_name = 'qr_camera_probe'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/' + package_name, ['package.xml']),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your_email@example.com',
    description='Bench probe: still-frame QR decoding for the Pi Camera Module 3',
    license='Apache License 2.0',
    tests_require=['pytest'],
    # 本包没有节点：scripts/test_camera.py 是台架脚本，用 python3 直接跑：
    #   python3 ros2_ws/src/qr_camera_probe/scripts/test_camera.py
    # 比赛用的节点在 pi_stack/src/qr_scanner（ros2 run qr_scanner qr_node）。
    entry_points={
        'console_scripts': [],
    },
)
