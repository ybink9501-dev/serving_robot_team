from pathlib import Path

root = Path('F:/ROS2/serving_robot_team')
control = root / 'team_project/scripts/team_control.py'
text = control.read_text(encoding='utf-8')
old = "env=os.environ.copy()\n"
new = """env=os.environ.copy()
# ROS entry points use the system interpreter; expose only this checkout's
# optional perception environment without replacing ROS's installed packages.
venv = local / 'venv'
sites = sorted((venv / 'lib').glob('python*/site-packages'))
if sites:
    env['PYTHONPATH'] = os.pathsep.join([str(sites[-1]), env.get('PYTHONPATH', '')])
    env['PATH'] = str(venv / 'bin') + os.pathsep + env.get('PATH', '')
"""
assert text.count(old) == 1
control.write_text(text.replace(old, new), encoding='utf-8', newline='\n')
(root / '.gitattributes').write_text(
    '# Keep Linux scripts and protected assets unchanged on Windows clones.\n'
    '* text=auto eol=lf\n', encoding='utf-8', newline='\n')
print('Updated personal runtime environment and checkout line endings.')
