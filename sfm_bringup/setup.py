from glob import glob
from setuptools import find_packages, setup

setup(name='sfm_bringup', version='0.1.0', packages=find_packages(),
      package_data={'sfm_bringup': ['rtk_sequences.tsv']},
      data_files=[('share/ament_index/resource_index/packages', ['resource/sfm_bringup']),
                  ('share/sfm_bringup', ['package.xml']),
                  ('share/sfm_bringup/launch', glob('launch/*.launch.py')),
                  ('share/sfm_bringup/rviz', glob('rviz/*.rviz')),
                  ('share/sfm_bringup/profiles', glob('profiles/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Jagennath Hari', maintainer_email='jh7454@nyu.edu',
      description='Dataset profiles and composable mapping bringup', license='BSD-3-Clause',
      tests_require=['pytest'])
