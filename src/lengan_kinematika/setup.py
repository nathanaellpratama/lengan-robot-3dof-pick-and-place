from glob import glob

from setuptools import find_packages, setup

package_name = 'lengan_kinematika'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nathanael',
    maintainer_email='user@example.com',
    description='FK, IK analitik, dan Jacobian lengan robot 3-DOF',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hitung = lengan_kinematika.cli:main',
            'uji_silang_tf = lengan_kinematika.uji_silang_tf:main',
            'demo_ik = lengan_kinematika.demo_ik:main',
        ],
    },
)
