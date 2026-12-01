import sys
if sys.prefix == '/local/standlm/robotarm/.pixi/envs/default':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/local/standlm/robotarm/src/install/ur_moveit_py'
