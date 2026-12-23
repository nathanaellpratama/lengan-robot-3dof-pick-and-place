from glob import glob

from setuptools import setup

paket = 'lengan_pnp'

setup(
    name=paket,
    version='0.1.0',
    packages=[paket],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + paket]),
        ('share/' + paket, ['package.xml']),
        ('share/' + paket + '/config', glob('config/*.yaml')),
        ('share/' + paket + '/urdf', glob('urdf/*.xacro')),
        ('share/' + paket + '/launch', glob('launch/*.launch.py')),
        ('share/' + paket + '/rviz', glob('rviz/*.rviz')),
        ('share/' + paket + '/data', glob('data/*.json')),
        ('share/' + paket + '/media', glob('media/*.png')),
        ('share/' + paket + '/media/pabrik', glob('media/pabrik/*.obj')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pengembang',
    description='Tahap 7: gripper statis, meja kerja, kubus, launch pick and place, uji 7A',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'penanda_rviz = lengan_pnp.penanda_rviz:main',
        'uji_7a = lengan_pnp.uji_7a:main',
        'regresi_7a = lengan_pnp.regresi_7a:main',
        'uji_7b = lengan_pnp.uji_7b:main',
        'tahap7 = lengan_pnp.tahap7:main',
        'konveyor = lengan_pnp.konveyor:main',
        'tahap8 = lengan_pnp.tahap8:main',
        'regresi_visual = lengan_pnp.regresi_visual:main',
        'analisis_produksi = lengan_pnp.analisis_produksi:main',
        'laporan_produksi = lengan_pnp.laporan_produksi:main',
        'foto_visual = lengan_pnp.foto_visual:main',
        'jejak_ujung = lengan_pnp.jejak_ujung:main',
        'sel_rviz = lengan_pnp.sel_rviz:main',
        'hitung_segitiga = lengan_pnp.segitiga:main',
        'tekstur = lengan_pnp.tekstur:main',
        'analisis_tahap8 = lengan_pnp.analisis_tahap8:main',
        'ringkas_tahap7 = lengan_pnp.ringkas_tahap7:main',
    ]},
)
