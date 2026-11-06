from glob import glob
from setuptools import setup

setup(
    name='truss_alignment', version='0.1.0', packages=['truss_alignment'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/truss_alignment']),
        ('share/truss_alignment', ['package.xml']),
        ('share/truss_alignment/config', glob('config/*.yaml')+glob('config/*.xml')),
        ('share/truss_alignment/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'PyYAML'], zip_safe=True,
    maintainer='IRL', maintainer_email='irl@todo.todo',
    description='Portable ArUco truss parking pose preview', license='Apache-2.0 AND MIT',
    entry_points={'console_scripts': [
        'camera = truss_alignment.camera:main',
        'detector = truss_alignment.detector:main',
        'alignment_preview = truss_alignment.alignment:main',
        'check_config = truss_alignment.config:main',
    ]},
)
