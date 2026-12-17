"""Python module・設定・説明用データをFoxy overlayへ配置する。"""
from glob import glob
from setuptools import find_packages, setup

setup(name='pm_planner', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/pm_planner']),
                  ('share/pm_planner', ['package.xml', 'README.md', 'README_perception_input.md']),
                  ('share/pm_planner/launch', glob('launch/*.launch.py')),
                  ('share/pm_planner/config', glob('config/*.yaml')),
                  ('share/pm_planner/examples', glob('examples/*.yaml')),
                  ('share/pm_planner/rviz', glob('rviz/*.rviz'))],
      install_requires=['setuptools'], tests_require=['pytest'], zip_safe=True,
      maintainer='kazuho', maintainer_email='kazuho.kobayashi.ynu@gmail.com', license='MIT',
      description='Patasmonkeyの参照経路・MPPI追従・自律実行管理',
      entry_points={'console_scripts': ['planner_preview = pm_planner.preview_node:main',
                                        'perception_preview = pm_planner.perception_preview:main',
                                        'mppi_poc = pm_planner.mppi_poc_node:main',
                                        'mppi_live_demo = pm_planner.mppi_live_demo:main',
                                        'mppi_sim = pm_planner.mppi_sim:main',
                                        'planner_pair = pm_planner.planner_pair:main',
                                        'execution_manager = pm_planner.execution_manager:main',
                                        'preview_mission = pm_planner.cli:main']})
