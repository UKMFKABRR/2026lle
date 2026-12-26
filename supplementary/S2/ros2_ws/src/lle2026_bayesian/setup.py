from glob import glob
from setuptools import setup

pkg = 'lle2026_bayesian'
setup(
    name=pkg, version='0.1.0', packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml', 'README.md']),
        ('share/' + pkg + '/launch', glob('launch/*.launch.py')),
        ('share/' + pkg + '/config', glob('config/*.json')),
    ],
    install_requires=['setuptools','numpy','scipy','matplotlib','scikit-learn','threadpoolctl'],
    tests_require=['pytest'], zip_safe=False, license='Proprietary',
    maintainer='LLE simulation maintainers', maintainer_email='noreply@example.com',
    description='Bayesian DFSM model and six-joint UKM Gazebo Fortress replay',
    entry_points={'console_scripts': [
        'bayesian_tune = lle2026_bayesian.tuning:main',
        'bayesian_evaluate = lle2026_bayesian.model:main',
        'bayesian_compare = lle2026_bayesian.compare:main',
        'bayesian_gait = lle2026_bayesian.gait:main',
        'gazebo_report = lle2026_bayesian.gazebo_report:main',
    ]},
)
