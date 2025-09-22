from setuptools import find_packages, setup

package_name = 'turtlebot_bug'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vinicius Rafael',
    maintainer_email='vrmc@ic.ufal.br',
    description='Nós ROS2 que implementa os algoritmos de BUG para TurtleBot3 no Webots',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tangent_bug_node = turtlebot_bug.tangent_bug_node:main',
            'zero_bug_node = turtlebot_bug.zero_bug_node:main',
            'one_bug_node = turtlebot_bug.one_bug_node:main',
            'improved_tangent_bug_node = turtlebot_bug.improved_tangent_bug_node:main',
        ],
    },
)
