from setuptools import setup

setup(
    name='shm_nav_transport_py', version='1.0.0',
    packages=['shm_nav_transport_py'],
    data_files=[('share/ament_index/resource_index/packages',
                 ['resource/shm_nav_transport_py']),
                ('share/shm_nav_transport_py', ['package.xml', 'README.md'])],
    install_requires=['setuptools'], extras_require={'test': ['pytest']},
    zip_safe=True, maintainer='Maik Knof', maintainer_email='maik.knof@gmx.de',
    description='Shared-memory occupancy-grid and costmap endpoints.', license='Apache-2.0',
)
