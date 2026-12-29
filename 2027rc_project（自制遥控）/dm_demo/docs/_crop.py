
import sys
from PIL import Image
src = r"C:\Users\Baneofallevil\.dsh\attachments\v1\objects\d8\d8d8e5866d81e787450c35fb16433144643910218cef2113fff044111b54af7d"
im = Image.open(src)
print("size", im.size)
box = (700, 1050, 1040, 1490)
crop = im.crop(box).resize(((box[2]-box[0])*4, (box[3]-box[1])*4), Image.LANCZOS)
out = r"D:\stm32\doc\ROBOCON\2027rc_project（自制遥控）\dm_demo\docs\stlink_pinout_zoom.png"
crop.save(out)
print("saved", out, crop.size)
