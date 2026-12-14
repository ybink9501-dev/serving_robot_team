from pathlib import Path
p=Path(r'F:\ROS2\serving_robot_team\team_project\scripts\mapping_session.py')
s=p.read_text(encoding='utf-8')
s=s.replace('import argparse,fcntl,json,math,os,signal,subprocess,time','import argparse,fcntl,json,math,os,signal,subprocess,time,shutil')
s=s.replace("    with (output/'personal_session_console.log').open('wb') as log:", "    # Scope the discovery workaround to this child; keep TEAM preflight checks.\n    real_ros2=shutil.which('ros2');cli_dir=output/'cli';cli_dir.mkdir()\n    shim=cli_dir/'ros2'\n    shim.write_text('#!/usr/bin/python3\\nimport os,sys\\na=sys.argv[1:]\\nif a==[\"node\",\"list\"]:a += [\"--no-daemon\",\"--spin-time\",\"3\"]\\nos.execv('+repr(real_ros2)+',[\"ros2\"]+a)\\n')\n    shim.chmod(0o755);child_env=os.environ.copy();child_env['PATH']=str(cli_dir)+os.pathsep+child_env['PATH']\n    with (output/'personal_session_console.log').open('wb') as log:")
s=s.replace('stdout=log,stderr=subprocess.STDOUT,start_new_session=True)', 'stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=child_env)')
p.write_text(s,encoding='utf-8',newline='\n')
