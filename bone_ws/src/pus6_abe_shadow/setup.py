from setuptools import setup

name = 'pus6_abe_shadow'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    entry_points={'console_scripts': ['shadow = pus6_abe_shadow.node:main']},
)
