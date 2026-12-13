from setuptools import setup

paket = 'lengan_eksperimen'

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
    description='Skenario uji berulang, CSV, dan metrik kontroler lengan 3-DOF',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'jalankan = lengan_eksperimen.jalankan:main',
        'tuning = lengan_eksperimen.tuning:main',
        'batas_skala = lengan_eksperimen.batas_skala:main',
        'buat_konfigurasi_skala = lengan_eksperimen.buat_konfigurasi_skala:main',
        'kirim = lengan_eksperimen.kirim:main',
        'buat_tabel_fuzzy = lengan_eksperimen.fuzzy:main',
        'setel_c = lengan_eksperimen.penyetelan:main',
        'evaluasi = lengan_eksperimen.evaluasi:main',
    ]},
)
