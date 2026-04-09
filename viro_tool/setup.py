from setuptools import setup

package_name = 'viro_tool'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='azeez',
    maintainer_email='azeez@todo.todo',
    description='Anomaly detection and log analysis utilities for Viro AMR.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'analyze_node = viro_tool.analyzer:main'
        ],
    },
)
