from setuptools import find_packages, setup

package_name = 'go2_nav_adapter'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Héctor Azpúrua',
    maintainer_email='hector.azpurua@gmail.com',
    description="The Go2 controllers' readiness for a navigation stack, and their keyboard teleop.",
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gait_manager = go2_nav_adapter.gait_manager:main',
            'keyboard_teleop = go2_nav_adapter.keyboard_teleop:main',
        ],
    },
)
