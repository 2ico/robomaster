import robomasterpy as rm

cmd = rm.Commander(ip='192.168.1.36', timeout=10)
try:
    print(cmd.version())
    print(cmd.do('quit'))
finally:
    cmd.close()
