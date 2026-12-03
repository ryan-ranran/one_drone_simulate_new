from setuptools import setup

package_name = 'visual_impact'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='one_drone',
    maintainer_email='team@example.com',
    description='Repeatable visual impact, blind approach, and retreat controller',
    license='MIT',
    entry_points={
        'console_scripts': [
            'visual_impact = visual_impact.impact_node:main',
        ],
    },
)
