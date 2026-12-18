#!/usr/bin/env python3
"""Show measured ROS values and commands read from a MAVProxy console log."""
from pathlib import Path
import re
import signal
import sys
import tkinter as tk

d=Path(sys.argv[1])
w=tk.Tk()
w.overrideredirect(True)
w.geometry('420x760+1180+0')
c=tk.Canvas(w,width=420,height=760,bg='#101d2e',highlightthickness=0)
c.pack()
white='#f6f9fc'
dim='#9db3c7'
blue='#6dc9ff'
gold='#ffbc63'
mint='#6ee7c3'


def label(x,y,s,size=13,color=white,bold=False,right=False,mono=False):
    return c.create_text(x,y,text=s,fill=color,anchor='e' if right else 'w',
                         font=('DejaVu Sans Mono' if mono else 'DejaVu Sans',-size,'bold' if bold else 'normal'))


def line(y):
    c.create_line(28,y,392,y,fill='#30415a')


label(28,38,'WildThumper + Puma 560',23,white,True)
label(28,69,'Gazebo Harmonic   /   ROS 2 Humble',15,dim)
line(99)
label(28,128,'БАЗА',14,gold,True)
label(392,128,'MAVProxy  ·  MANUAL',15,gold,False,True)
status=label(28,168,'',22,white,True)
speed=label(392,168,'',23,white,True,True)
rc=label(28,206,'',16,dim,False,False,True)
yaw=label(28,236,'',16,dim,False,False,True)
line(266)
label(28,296,'МАНИПУЛЯТОР',14,blue,True)
label(392,296,'/joint_states  ·  рад',15,blue,False,True)
bars=[]
for i in range(6):
    y=340+40*i
    label(28,y,f'J{i+1}',16,white,True)
    c.create_line(76,y,300,y,fill='#2b415a',width=7)
    c.create_line(188,y-8,188,y+8,fill=dim,width=1)
    bars.append((c.create_line(188,y,188,y,fill=blue,width=7),label(392,y,'',17,white,False,True,True)))
line(579)
label(28,609,'КОМАНДЫ MAVPROXY',14,gold,True)
loglabels=[label(28,640+24*i,'',15,dim,False,False,True) for i in range(3)]
line(713)
clock=label(28,737,'',14,mint,True)
label(392,737,'/odom',14,dim,False,True)
def update():
    try:
        row=(d/'telemetry.csv').read_text().splitlines()[-1]
        t,x,y,z,v,tilt,heading,*q=map(float,row.split(','))
        data=(d/'console.log').read_text(errors='replace')
        cmds=[]
        vals={1:1500,3:1500}
        for s in data.splitlines():
            cmd=re.fullmatch(r'(?:MANUAL> )?(rc [13] [0-9]+|arm throttle|mode MANUAL|disarm)',s.strip())
            if cmd and (not cmds or cmd[1]!=cmds[-1]):
                cmds.append(cmd[1])
                if cmd[1].startswith('rc '):
                    _,axis,value=cmd[1].split()
                    vals[int(axis)]=int(value)
        armed=data.rfind('Throttle armed')>data.rfind('Throttle disarmed')
        c.itemconfigure(status,text='ARMED' if armed else 'DISARMED',fill=mint if armed else dim)
        c.itemconfigure(speed,text=f'{v:.2f} м/с')
        c.itemconfigure(rc,text=f'RC1   {vals[1]}       RC3   {vals[3]}')
        c.itemconfigure(yaw,text=f'Курс {heading:+6.1f}°   Наклон {tilt:4.2f}°')
        for i,angle in enumerate(q):
            a,b=bars[i]
            c.coords(a,188,340+40*i,188+112*max(-1,min(1,angle)),340+40*i)
            c.itemconfigure(b,text=f'{angle:+.3f}')
        for label_id,command in zip(loglabels,(['']*3+cmds)[-3:]):
            c.itemconfigure(label_id,text='> '+command if command else '')
        c.itemconfigure(clock,text=f'Время симуляции    {t:.2f} с')
    except (OSError,ValueError,IndexError):
        pass
    w.after(75,update)
signal.signal(signal.SIGINT,lambda *args:w.quit())
update()
w.mainloop()
