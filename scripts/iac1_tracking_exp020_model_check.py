#!/usr/bin/env python3
"""Check the original exp020 preview model."""
from gazebo_scene_model_check import main


if __name__ == '__main__':
    main(model='fr3_iac1_tracking_exp020', world_name='iac1_tracking_exp020',
         tool='fr3_exp020', table_name='tracking_exp020_table',
         initial_file='iac1_tracking_exp020_initial.json')
