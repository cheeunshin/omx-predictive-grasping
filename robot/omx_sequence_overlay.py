"""Camera-only annotations. Does not plan or send motor commands."""
import numpy as np

COLORS={'red':(0,0,235),'blue':(235,80,0),'green':(0,170,0)}
PREVIEW_SECONDS=10.98

def pixel(xy,inverse,width,height):
    p=inverse@np.array([float(xy[0]),float(xy[1]),1.])
    if not np.all(np.isfinite(p)) or abs(p[2])<1e-9:return None
    u,v=p[:2]/p[2]
    if not (0<=u<width and 0<=v<height):return None
    return min(width-1,int(round(u))),min(height-1,int(round(v)))

def annotate(frame,homography,points,predictions,active):
    import cv2
    image=frame.copy();height,width=image.shape[:2];inverse=np.linalg.inv(homography)
    origin=pixel((0,0),inverse,width,height)
    if origin:
        cv2.drawMarker(image,origin,(0,215,255),cv2.MARKER_CROSS,18,2)
        cv2.putText(image,'origin',(origin[0]+8,origin[1]+17),cv2.FONT_HERSHEY_SIMPLEX,.38,(0,140,180),1)
    text_rows=[]
    for color,bgr in COLORS.items():
        observed=points.get(color,[]);future=predictions.get(color)
        for xy in observed:
            uv=pixel(xy,inverse,width,height)
            if uv:
                cv2.circle(image,uv,5,(255,255,255),-1)
                cv2.circle(image,uv,3,bgr,-1)
                x=max(2,min(width-170,uv[0]+8));y=max(80,min(height-78,uv[1]-9))
                cv2.putText(image,f'{color} now ({xy[0]:+.1f},{xy[1]:+.1f})',(x,y),cv2.FONT_HERSHEY_SIMPLEX,.38,bgr,1)
        if future is not None:
            uv=pixel(future,inverse,width,height)
            if uv:
                cv2.drawMarker(image,uv,(255,255,255),cv2.MARKER_CROSS,24,4)
                cv2.drawMarker(image,uv,bgr,cv2.MARKER_CROSS,22,2)
                if color==active:cv2.circle(image,uv,16,(0,170,255),2)
                x=max(2,min(width-180,uv[0]+9));y=max(80,min(height-78,uv[1]+17))
                cv2.putText(image,f'{color} future',(x,y),cv2.FONT_HERSHEY_SIMPLEX,.4,bgr,1)
                if len(observed)==1:
                    current=pixel(observed[0],inverse,width,height)
                    if current:cv2.line(image,current,uv,bgr,1)
        now_text=f'({observed[0][0]:+.1f},{observed[0][1]:+.1f})' if len(observed)==1 else '--'
        future_text=f'({future[0]:+.1f},{future[1]:+.1f})' if future is not None else 'warming up'
        text_rows.append((f'{color}: now {now_text} -> future {future_text} mm',bgr))
    cv2.rectangle(image,(0,height-72),(width,height),(245,245,245),-1)
    for index,(text,bgr) in enumerate(text_rows):
        cv2.putText(image,text,(8,height-51+index*22),cv2.FONT_HERSHEY_SIMPLEX,.4,bgr,1)
    return image
