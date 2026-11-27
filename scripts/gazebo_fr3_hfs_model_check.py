#!/usr/bin/env python3
"""Check the default gazebo-fr3-hfs preview model."""
from gazebo_scene_model_check import main


if __name__ == '__main__':
    main(model='fr3_hfs', world_name='fr3_hfs', tool='fr3_hfs',
         table_name='fr3_hfs_table', initial_file='gazebo-fr3-hfs/fr3_hfs_initial.json')
