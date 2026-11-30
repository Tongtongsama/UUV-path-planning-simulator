from PIL import Image, ImageDraw, ImageFont
from pathlib import Path

out=Path(__file__).with_name('system_data_flow.png')
im=Image.new('RGB',(1800,2100),'white'); d=ImageDraw.Draw(im)
font=ImageFont.truetype('arial.ttf',37); bold=ImageFont.truetype('arialbd.ttf',43)
items=[
('Mission and guidance (trial.py)','Known map, start and goal → reference path and tracking target'),
('Feedback control and thrust allocation','Requested (X, M) → bounded upper and lower thruster commands'),
('Command transport','ROS 2 command topic and append-only commands.ipc.jsonl'),
('Gateway','Incremental JSONL read; sequence, timestamp and freshness checks'),
('LOTUSim / Gazebo and xdyn','WebSocket state exchange, applied forces and dynamics integration'),
('Returned state and trial records','ROS 2 state feedback; transactions.jsonl and state.jsonl')]
for i,(title,body) in enumerate(items):
 y=90+i*315; d.rounded_rectangle((220,y,1660,y+205),radius=18,outline='#20465d',width=5,fill='#f5f9fc')
 d.text((280,y+37),title,font=bold,fill='#122a39')
 d.text((280,y+105),body,font=font,fill='#263b47')
 if i<5:
  x=940; d.line((x,y+208,x,y+293),fill='#20465d',width=7)
  d.polygon([(x-18,y+275),(x+18,y+275),(x,y+302)],fill='#20465d')
d.line([(180,1870),(80,1870),(80,175),(210,175)],fill='#357b91',width=8,joint='curve')
d.polygon([(192,157),(192,193),(220,175)],fill='#357b91')
d.text((15,1950),'Next-step state feedback closes the control loop',font=font,fill='#357b91')
im.save(out,dpi=(220,220)); print(out)
