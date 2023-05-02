from setuptools import setup

package_name = 'catch_them_all_py_pkg'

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
    maintainer='user',
    maintainer_email='asmaslov4@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'world_node = catch_them_all_py_pkg.world:main',
            'hunter_node = catch_them_all_py_pkg.hunter:main',
            'detector_node = catch_them_all_py_pkg.detector:main',
            'operator_node = catch_them_all_py_pkg.operator:main'
        ],
    },
)
