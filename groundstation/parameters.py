"""Schema 2 catalogue; the original 83 entries retain their schema-1 order."""
import math

def catalog():
    names=['位置比例增益','水平限速','水平加速度上限','爬升限速','下降限速','高度比例增益',
           '光流角度比例','光流旋转补偿比例','光流低通截止','最低 SQUAL','启用磁场融合','磁场参考幅值','磁偏角',
           '起飞与校准电压基准','飞行中持续欠压阈值','遥控超时','测距偏移','光流陀螺延迟','启用加速度标定','启用陀螺标定']
    units=['1/s','m/s','m/s²','m/s','m/s','1/s','rad/count','比例','Hz','计数','0/1','场强单位','rad','V','V','ms','m','ms','0/1','0/1']
    lows=[.05,.02,.05,.05,.05,.1,.0001,-3,0,0,0,5,-math.pi,3,2.6,200,-.1,0,0,0]
    highs=[3,.4,1,.4,.4,3,.01,3,30,255,1,20000,math.pi,3.8,3.5,1000,.1,80,1,1]
    defaults=[.8,.4,.3,.4,.2,.8,.002131944,1.526887,8,25,0,50,0,3.25,2.8,500,0,48,0,0]
    result=[]
    for n,(name,unit,low,high,default) in enumerate(zip(names,units,lows,highs,defaults),1):
        result.append(dict(id=n,name=name,unit=unit,minimum=low,maximum=high,default=default,
                           step=8 if n==18 else 1 if n in (10,11,16,19,20) else 'any',category='基础'))
    for base,label,unit in ((32,'加速度','g'),(48,'陀螺','rad/s'),(64,'磁场','原始计数')):
        for offset in range(12):
            bias=offset<3; name=f'{label}偏置 {"xyz"[offset]}' if bias else f'{label}矩阵 {(offset-3)//3+1},{(offset-3)%3+1}'
            bound=32768 if base==64 else .5
            result.append(dict(id=base+offset,name=name,unit=unit if bias else '比例',minimum=-bound if bias else -100,
                maximum=bound if bias else 100,default=1 if offset in (3,7,11) else 0,step='any',category='标定'))
    gains=[.065,.08,.0006,.055,.04,.0012,.3,0,0,3,0,0,3,0,0,6,0,0,.015,.001,0,.015,.001,0,1.5,2,.1]
    for index,label in enumerate(('横滚角速度','俯仰角速度','偏航角速度','横滚角度','俯仰角度','偏航角度','前向速度','右向速度','垂直速度')):
        for k in range(3):
            id_=96+index*3+k
            maximum=(.02,.003,.001)[k] if 114<=id_<=119 else 5 if k==2 else 20
            result.append(dict(id=96+index*3+k,name=f'{label} K{"pid"[k]}',unit='原控制器单位',minimum=0,
                maximum=maximum,default=gains[index*3+k],step='any',category='PID'))
    for id_,name,unit,maximum,default in ((21,'启用延迟导航（实验）','0/1',1,0),(22,'光流图像延迟','ms',200,0),
        (23,'外部位置保留时间','ms',100,100),(24,'几何误差加速度界','m/s²',100,40)):
        result.append(dict(id=id_,name=name,unit=unit,minimum=0,maximum=maximum,default=default,
                           step='any' if id_==24 else 1,category='基础'))
    return result

CATALOG=catalog()
