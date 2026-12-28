from setuptools import find_packages, setup

package_name = 'amr_base'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ar08',
    maintainer_email='ar08@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'base_node = amr_base.base_node:main',
            'scan_filter = amr_base.scan_filter:main',
            'motion_watchdog = amr_base.motion_watchdog:main',
        ],
    },
)
