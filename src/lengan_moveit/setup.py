from setuptools import setup

paket = 'lengan_moveit'

setup(
    name=paket,
    version='0.1.0',
    packages=[paket],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + paket]),
        ('share/' + paket, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nathanael',
    description='Jembatan FollowJointTrajectory ke kontroler sendi, lantai planning scene, uji tahap 6',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'jembatan_ftj = lengan_moveit.jembatan_ftj:main',
        'lantai = lengan_moveit.lantai:main',
        'uji_langkah_a = lengan_moveit.uji_langkah_a:main',
        'uji_ik = lengan_moveit.uji_ik:main',
        'misi_moveit = lengan_moveit.misi_moveit:main',
    ]},
)
