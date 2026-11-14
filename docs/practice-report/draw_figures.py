from PIL import Image, ImageDraw, ImageFont
from pathlib import Path
import math
OUT=Path(__file__).resolve().parent/'figures'; OUT.mkdir(exist_ok=True)
FONT='/System/Library/Fonts/Supplemental/Times New Roman.ttf'
F=ImageFont.truetype(FONT,56)
SM=ImageFont.truetype(FONT,56)
class Diagram:
 def __init__(self,h=920):
  self.im=Image.new('RGB',(2000,h),'white'); self.d=ImageDraw.Draw(self.im)
 def box(self,x,y,w,h,t):
  self.d.rectangle((x,y,x+w,y+h),fill='white',outline='black',width=3)
  lines=t.split('\n'); lh=66
  start=y+(h-lh*len(lines))/2
  for i,s in enumerate(lines):
   bb=self.d.textbbox((0,0),s,font=F); tw=bb[2]-bb[0]
   assert tw<w-24,(t,tw,w)
   self.d.text((x+(w-tw)/2,start+i*lh),s,font=F,fill='black')
 def arrow(self,pts):
  self.d.line(pts,fill='black',width=4,joint='curve')
  x,y=pts[-1]; px,py=pts[-2]; a=math.atan2(y-py,x-px); n=19
  self.d.polygon([(x,y),(x-n*math.cos(a)-9*math.sin(a),y-n*math.sin(a)+9*math.cos(a)),(x-n*math.cos(a)+9*math.sin(a),y-n*math.sin(a)-9*math.cos(a))],fill='black')
 def label(self,x,y,s):
  bb=self.d.textbbox((0,0),s,font=SM); self.d.text((x-(bb[2]-bb[0])/2,y),s,font=SM,fill='black')
 def save(self,key): self.im.save(OUT/(key+'.png'),dpi=(300,300))
# Acoustic inputs retain their distinct physical roles and merge only at association.
d=Diagram(920)
x=[50,720,1390]; w=560; h=180
for X,t in zip(x,['Кадри напрямку\nза час фрази','Відбір кадрів\nі нерухомість','Колова оцінка\nта якість']):d.box(X,40,w,h,t)
d.arrow([(610,130),(720,130)]);d.arrow([(1280,130),(1390,130)])
for X,t in zip(x,['Скани лідара\nза час фрази','Кластери\nта узгодження','Зіставлення\nв секторі']):d.box(X,370,w,h,t)
d.arrow([(610,460),(720,460)]);d.arrow([(1280,460),(1390,460)])
d.arrow([(1670,220),(1670,370)])
d.box(1390,700,w,h,'Вільна точка\nпід’їзду'); d.arrow([(1670,550),(1670,700)])
d.save('acoustic')
# RGB-D: imagery and depth merge in backprojection; map transformation stays explicit.
d=Diagram(720)
d.box(50,50,w,h,'Кольорове\nзображення');d.box(720,50,w,h,'Область\nі клас об’єкта');d.box(1390,50,w,h,'Карта і системи\nкоординат')
d.arrow([(610,140),(720,140)])
d.box(50,440,w,h,'Глибина\nі калібрування');d.box(720,440,w,h,'Просторове\nположення');d.box(1390,440,w,h,'Вільна точка\nпід’їзду')
d.arrow([(1000,230),(1000,440)]);d.arrow([(610,530),(720,530)]);d.arrow([(1280,530),(1390,530)]);d.arrow([(1670,230),(1670,440)])
d.save('rgbd')
# Manager owns navigation; monitor requests control and emits grounded speech events.
d=Diagram(1210)
for X,t in zip(x,['Мовлення\nWhisperX','Намір\nOpenAI','Менеджер\nзавдання']):d.box(X,30,w,h,t)
d.arrow([(610,120),(720,120)]);d.arrow([(1280,120),(1390,120)])
for X,t in zip(x,['Сенсорні\nспостереження','Просторова\nприв’язка цілі','Навігація\nNav2']):d.box(X,420,w,h,t)
d.arrow([(610,510),(720,510)])
d.arrow([(1280,510),(1330,510),(1330,180),(1390,180)])
d.arrow([(1620,210),(1620,420)]);d.arrow([(1720,420),(1720,210)])
for X,t in zip(x,['Браузерне\nвідтворення','Голосовий\nкомпонент','Монітор у\nменеджері']):d.box(X,820,w,h,t)
d.arrow([(1390,210),(1360,210),(1360,710),(1000,710),(1000,820)])
d.arrow([(720,910),(610,910)])
link=[(1950,910),(1980,910),(1980,120),(1950,120)]
d.arrow(link);d.arrow(list(reversed(link)))
d.label(1000,1100,'Менеджер підтверджує події для голосового компонента')
d.save('architecture')
# Navigation transitions stay separate from asynchronous speech.
d=Diagram(1190);xs=[30,530,1030,1530];ww=440
for X,t in zip(xs,['Очікування','Обробка\nкоманди','Визначення\nцілі','Навігація']):d.box(X,30,ww,180,t)
for a,b in zip(xs,xs[1:]):d.arrow([(a+ww,120),(b,120)])
d.box(1030,400,ww,180,'Уточнення');d.arrow([(1250,210),(1250,400)])
d.arrow([(1030,490),(750,490),(750,210)])
d.box(1530,400,ww,180,'Перевірка\nзавершення');d.arrow([(1750,210),(1750,400)])
d.box(30,400,ww,180,'Скасування\nабо ліміт')
d.arrow([(250,580),(250,700),(1750,700),(1750,580)])
d.box(1030,900,ww,180,'Голосове\nповідомлення');d.box(1530,900,ww,180,'Подія\nрезультату')
d.arrow([(1750,580),(1900,580),(1900,790),(1750,790),(1750,900)])
d.arrow([(1530,990),(1470,990)])
d.label(1000,1120,'Монітор спостерігає; менеджер підтверджує переходи')
d.save('states')
print('Report diagrams generated')
