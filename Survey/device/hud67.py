"""640 x 480 on-device layout. Uses only original Maix image primitives."""
from field67 import space_label,acknowledged,summary

def slots(width,height,weights):
    n=len(weights)
    gap=8
    total=width-(n+1)*gap
    x=gap
    out=[]
    for i,w in enumerate(weights):
        size=int(total*w) if i<n-1 else width-x-gap
        out.append((x,height-70,size,61))
        x+=size+gap
    return out

def saved(hud,w,h,rect,label,palette,data,sname,ack,ip):
    bg,border,white,gray,cyan,yellow,green,red,dark=palette
    use_l1=data.get('laser_requested')
    text,good=summary(data,use_l1,ack)
    color=green if good else yellow
    if use_l1 and not acknowledged(ack):color=red
    cam,imu,l1=data['saved']
    hz=data['camera_timing'].get('hz')
    hud.draw_rect(0,0,w,h,bg,thickness=-1)
    hud.draw_string(24,18,'松果智能量房仪   /   '+sname[4:].replace('_','   '),gray,scale=.82)
    hud.draw_string(24,65,text,color,scale=1.3)
    if use_l1:
        label(hud,(w-202,57,174,49),'停测关光已应答' if acknowledged(ack) else '请立即核对关光',color,scale=.83)
    items=[('图像',cam),('IMU',imu),('激光',l1 if use_l1 else '关闭')]
    x=20
    for key,val in items:
        sz=(w-56)//3
        rect(hud,x,128,sz,94,10,fill_col=dark)
        label(hud,(x,130,sz,34),key,gray,scale=.79)
        label(hud,(x,166,sz,46),str(val),white,scale=1.05)
        x+=sz+8
    meta=('%.1f fps'%hz if hz else '帧率未知')+'     ·     待查 %s 项     ·     面壁复核 %s 次'%(data.get('unresolved','—'),data.get('received',0))
    label(hud,(20,229,w-40,42),meta,white,scale=.85)
    msg=data.get('stop_cause') or ('同一局域网内打开电脑工作台，接收本段' if use_l1 else '已保存影像和惯性记录  ·  无激光段不定尺')
    label(hud,(20,280,w-40,44),msg,gray if good else yellow,scale=.84)
    label(hud,(20,326,w-40,42),str(data.get('zone',''))+'    ·    '+ip,cyan,scale=.9)
    result_buttons(hud,w,h,rect,label,palette,False)

def result_buttons(hud,w,h,rect,label,palette,extended):
    bg,border,white,gray,cyan,yellow,green,red,dark=palette
    for i,text in enumerate([('左右 · 查看记录' if extended else '左右 · 查看轮廓'),'中键 · 返回取景']):
        b=(18+i*(w//2-12),h-86,w//2-24,68)
        rect(hud,*b,12,fill_col=dark,border_col=cyan if i==0 else border,border_w=2)
        label(hud,b,text,cyan if i==0 else white,scale=.98)

def preview(hud,box,snap,palette,label):
    import outline68
    try:
        outline68.draw(hud,box,snap,palette,label)
    except Exception:
        hud.draw_rect(*box,palette[0],thickness=-1)
        label(hud,box,'预览暂不可用',palette[5],scale=.76)

def result_map(hud,w,h,rect,label,palette,snap,sname,ack):
    bg,border,white,gray,cyan,yellow,green,red,dark=palette
    hud.draw_rect(0,0,w,h,bg,thickness=-1)
    label(hud,(18,10,w-36,42),'现场速览  /  '+sname[4:].replace('_','   '),white,scale=.94)
    preview(hud,(18,59,w-36,260),snap,palette,label)
    bad=ack and not acknowledged(ack)
    label(hud,(18,332,w-36,42),'请立即核对关光' if bad else '装机后外参待核，轮廓仅供补扫参考',red if bad else gray,scale=.79)
    result_buttons(hud,w,h,rect,label,palette,True)
