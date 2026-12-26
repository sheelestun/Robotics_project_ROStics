from setuptools import setup

setup(name='wheel_balance', version='0.1.0', packages=['wheel_balance'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/wheel_balance']),
                  ('share/wheel_balance', ['package.xml'])],
      entry_points={'console_scripts': ['balance = wheel_balance.node:main']})
