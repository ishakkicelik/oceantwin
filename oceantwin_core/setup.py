from glob import glob
from pathlib import Path

from setuptools import setup

package = 'oceantwin_core'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    package_data={package: ['config/*', 'scenarios/*', 'viewer/*', 'viewer/models/*', 'gazebo_assets/*', 'maps/*', 'turbines/*']},
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package]),
                ('share/' + package, ['package.xml']),
                # Copies of the 3-D models for RViz and Gazebo: package://oceantwin_core/models/otter.glb
                ('share/' + package + '/models', glob('oceantwin_core/viewer/models/*.glb'))],
    python_requires='>=3.10',
    install_requires=['numpy', 'pyyaml', 'pillow'],
    extras_require={'plot': ['matplotlib'], 'learn': ['gymnasium'], 'test': ['pytest', 'scipy', 'matplotlib']},
    license='MIT',
    author='Ismail Hakki Celik',
    url='https://github.com/ishakkicelik/oceantwin',
    long_description=Path(__file__).resolve().with_name('README.md').read_text(encoding='utf-8'),
    long_description_content_type='text/markdown',
    zip_safe=False,
    description='Simulation, control and digital twin of ROVs, AUVs, USVs and ships in a realistic sea',
    entry_points={'console_scripts': ['oceantwin = oceantwin_core.cli:main']},
)
