import cv2
import numpy as np
import RPi.GPIO as GPIO
from time import sleep
from time import time
import pyrebase
from threading import Thread



A1 = 16
A2=18
Ae=32

B1 = 15
B2=13
Be=33


serv=11

TRIG=40
ECHO=38

GPIO.setwarnings(False)
GPIO.setmode(GPIO.BOARD)
GPIO.setup(A1, GPIO.OUT, initial=GPIO.HIGH)
GPIO.setup(A2, GPIO.OUT, initial=GPIO.HIGH)
GPIO.setup(B1, GPIO.OUT, initial=GPIO.HIGH)
GPIO.setup(B2, GPIO.OUT, initial=GPIO.HIGH)
GPIO.setup(Ae,GPIO.OUT)
GPIO.setup(Be,GPIO.OUT)

enableA = GPIO.PWM(Ae,200)
enableB = GPIO.PWM(Be,200)

enableA.start(0)
enableB.start(0)

enableA.ChangeDutyCycle(40)
enableB.ChangeDutyCycle(40)

GPIO.setup(serv,GPIO.OUT)
servo1 = GPIO.PWM(serv,50)

servo1.start(0)

obs=0


config = {
  "apiKey": "TOrcbkSjYnFsHkAQ19hei66RIuUgo1GZRUBFqPQQ",
  "authDomain": "iotrobot-25988-firebaseapp.com",
  "databaseURL": "https://iotrobot-25988-default-rtdb.firebaseio.com/",
  "storageBucket": "iotrobot-25988-appspot.com"
}

firebase = pyrebase.initialize_app(config)
db = firebase.database()

def gate(val):
    angle = float(val)
    servo1.ChangeDutyCycle(2+(angle/18))
    sleep(0.2)
    servo1.ChangeDutyCycle(0)

def collision():
    global obs
    GPIO.setup(TRIG,GPIO.OUT)
    GPIO.setup(ECHO,GPIO.IN)
    GPIO.output(TRIG,False)
    sleep(0.2)
    GPIO.output(TRIG,True)
    sleep(0.00001)
    GPIO.output(TRIG,False)
    while GPIO.input(ECHO)==0:
        pulse_start=time()
    while GPIO.input(ECHO)==1:
        pulse_end=time()
    pulse_duration=pulse_end-pulse_start
    distance=pulse_duration*17150
    distance=round(distance,2)
    print("distance:",distance,"cm")
    if(distance<6):
        obs=1
    else:
        obs=0
    

def backward():
    enableA.ChangeDutyCycle(40)
    enableB.ChangeDutyCycle(40)
    GPIO.output(A1, True)
    GPIO.output(A2, False)
    GPIO.output(B1, True)
    GPIO.output(B2, False)
    print("backward")

	

    
def left():
    enableA.ChangeDutyCycle(40)
    enableB.ChangeDutyCycle(40)
    GPIO.output(A1, True)
    GPIO.output(A2, False)
    GPIO.output(B2, True)
    GPIO.output(B1, False)
    print("left")

def right():
    enableA.ChangeDutyCycle(40)
    enableB.ChangeDutyCycle(40)
    GPIO.output(A2, True)
    GPIO.output(A1, False)
    GPIO.output(B1, True)
    GPIO.output(B2, False)
    print("right")

def stop():
    enableA.ChangeDutyCycle(0)
    enableB.ChangeDutyCycle(0)
    GPIO.output(A2, False)
    GPIO.output(A1, False)
    GPIO.output(B1, False)
    GPIO.output(B2, False)	
    print("stop")	

def forward():
    global state
    global obs
    if(state=='1'):
        if(obs==0):
            enableA.ChangeDutyCycle(40)
            enableB.ChangeDutyCycle(40)
            GPIO.output(A2, True)
            GPIO.output(A1, False)
            GPIO.output(B2, True)
            GPIO.output(B1, False)
            print("forward")
        else:
            stop()
            gate(180)
            collision()
            sleep(1)
            gate(90)
            sleep(1)
            if(obs==0):
                left()
                sleep(2)
                stop()
                enableA.ChangeDutyCycle(40)
                enableB.ChangeDutyCycle(40)
                GPIO.output(A2, True)
                GPIO.output(A1, False)
                GPIO.output(B2, True)
                GPIO.output(B1, False)
                print("forward")
                sleep(2)
                stop()
            else:
                gate(0)
                collision()
                sleep(1)
                gate(90)
                sleep(1)
                if(obs==0):
                    right()
                    sleep(2)
                    stop()
                    enableA.ChangeDutyCycle(40)
                    enableB.ChangeDutyCycle(40)
                    GPIO.output(A2, True)
                    GPIO.output(A1, False)
                    GPIO.output(B2, True)
                    GPIO.output(B1, False)
                    print("forward")
                    sleep(2)
                    stop()
                else:
                    stop()
                
                
                
            
            
    else:
        enableA.ChangeDutyCycle(40)
        enableB.ChangeDutyCycle(40)
        GPIO.output(A2, True)
        GPIO.output(A1, False)
        GPIO.output(B2, True)
        GPIO.output(B1, False)
        print("forward")
        
        
def blob_detect(image,                  
                hsv_min,                
                hsv_max,                
                blur=0,                
                blob_params=None,       
                search_window=None,    
                imshow=False
               ):


    if blur > 0: 
        image    = cv2.blur(image, (blur, blur))
        if imshow:
            cv2.imshow("Blur", image)
            cv2.waitKey(0)
    
    if search_window is None: 
        search_window = [0.0, 0.0, 1.0, 1.0]
    
    hsv     = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    
    mask    = cv2.inRange(hsv,hsv_min, hsv_max)
    
    if imshow:
        cv2.imshow("HSV Mask", mask)
    
    mask = cv2.dilate(mask, None, iterations=2)

    if imshow:
        cv2.imshow("Dilate Mask", mask)   
        cv2.waitKey(0)
        
    mask = cv2.erode(mask, None, iterations=2)
    
    if imshow:
        cv2.imshow("Erode Mask", mask)
        cv2.waitKey(0)
    
    mask = apply_search_window(mask, search_window)
    
    if imshow:
        cv2.imshow("Searching Mask", mask)
        cv2.waitKey(0)

    if blob_params is None:
        params = cv2.SimpleBlobDetector_Params()
         
        params.minThreshold = 0
        params.maxThreshold = 100
        
        params.filterByArea = True
        params.minArea = 30
        params.maxArea = 20000
         
        params.filterByCircularity = True
        params.minCircularity = 0.1
         
        params.filterByConvexity = True
        params.minConvexity = 0.5
         
        params.filterByInertia =True
        params.minInertiaRatio = 0.5
         
    else:
        params = blob_params     

    detector = cv2.SimpleBlobDetector_create(params)

    reversemask = 255-mask
    
    if imshow:
        cv2.imshow("Reverse Mask", reversemask)
        cv2.waitKey(0)
        
    keypoints = detector.detect(reversemask)

    return keypoints, reversemask


def draw_keypoints(image,                 
                   keypoints,               
                   line_color=(0,0,255),    
                   imshow=False             
                  ):
    
    im_with_keypoints = cv2.drawKeypoints(image, keypoints, np.array([]), line_color, cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS)
 
    if imshow:
        cv2.imshow("Keypoints", im_with_keypoints)
        
    return(im_with_keypoints)

def draw_window(image,             
                window_adim,        
                color=(255,0,0),    
                line=5,             
                imshow=False        
               ):
    
    rows = image.shape[0]
    cols = image.shape[1]
    
    x_min_px    = int(cols*window_adim[0])
    y_min_px    = int(rows*window_adim[1])
    x_max_px    = int(cols*window_adim[2])
    y_max_px    = int(rows*window_adim[3])  
    
    image = cv2.rectangle(image,(x_min_px,y_min_px),(x_max_px,y_max_px),color,line)
    
    if imshow:
        cv2.imshow("Keypoints", image)

    return(image)

def draw_frame(image,
               dimension=0.3,      
               line=2              
    ):
    
    rows = image.shape[0]
    cols = image.shape[1]
    size = min([rows, cols])
    center_x = int(cols/2.0)
    center_y = int(rows/2.0)
    
    line_length = int(size*dimension)
    
    image = cv2.line(image, (center_x, center_y), (center_x+line_length, center_y), (0,0,255), line)
    image = cv2.line(image, (center_x, center_y), (center_x, center_y+line_length), (0,255,0), line)
    
    return (image)


def apply_search_window(image, window_adim=[0.0, 0.0, 1.0, 1.0]):
    rows = image.shape[0]
    cols = image.shape[1]
    x_min_px    = int(cols*window_adim[0])
    y_min_px    = int(rows*window_adim[1])
    x_max_px    = int(cols*window_adim[2])
    y_max_px    = int(rows*window_adim[3])    
    
    mask = np.zeros(image.shape,np.uint8)
    mask[y_min_px:y_max_px,x_min_px:x_max_px] = image[y_min_px:y_max_px,x_min_px:x_max_px]   
    
    return(mask)
    
def blur_outside(image, blur=5, window_adim=[0.0, 0.0, 1.0, 1.0]):
    rows = image.shape[0]
    cols = image.shape[1]
    x_min_px    = int(cols*window_adim[0])
    y_min_px    = int(rows*window_adim[1])
    x_max_px    = int(cols*window_adim[2])
    y_max_px    = int(rows*window_adim[3])    
    
    mask    = cv2.blur(image, (blur, blur))
    mask[y_min_px:y_max_px,x_min_px:x_max_px] = image[y_min_px:y_max_px,x_min_px:x_max_px]   
    
    return(mask)
    
def checkturn(image, xpix, ypix):
    rows = float(image.shape[0])
    cols = float(image.shape[1])
    
    center_x    = 0.5*cols
    center_y    = 0.5*rows

    xrel = (xpix - center_x)
    yrel = (ypix - center_y)
    
    print("x = %3d  y= %3d"%(xrel, yrel))
    if(xrel<-50):
        left()
    elif(xrel>50):
        right()
    else:
        if(yrel>125):
            #
            forward()
        else:
            stop()
    
    
myData = db.child("control").get().val()
state = myData["state"]
direction = myData["direction"]

def threaded_function(arg):
    global myData
    global state
    global direction

    while True:
        myData = db.child("control").get().val()
        state = myData["state"]
        direction = myData["direction"]
        print(direction)
        sleep(0.5)
 
        
def threaded_function1(args):
    global state
    global direction
    global obs

    blue_min = (0,170,160)
    blue_max = (35, 255, 255) 

    window = [0, 0, 1, 1]
    SOURCE = 'video'
    x=0
    y=0


    while(state!='2'):
        
        if state=='1':
            if SOURCE == 'video':
                cap = cv2.VideoCapture(0)
                while(True):
                    #collision()
                    ret, frame = cap.read()
                    keypoints, _ = blob_detect(frame, blue_min, blue_max, blur=3, 
                                                blob_params=None, search_window=window, imshow=False)
                    frame     = draw_window(frame, window)

                    draw_keypoints(frame, keypoints, imshow=True)
                    val=0
                    for i, keyPoint in enumerate(keypoints):
                        val=1
                        x = keyPoint.pt[0]
                        y = keyPoint.pt[1]
                        s = keyPoint.size
                        print ("kp %d: s = %3d   x = %3d  y= %3d"%(i, s, x, y))
                        break
                    if(val==0):
                        x=0
                        y=0
                    collision()
                    checkturn(frame, x,y)
                    if(cv2.waitKey(1) & 0xFF == ord('q') or state!='1'):
                        cv2.destroyAllWindows()
                        cap.release()
                        break
        else:
            while(True):
                collision()
                print("manual")
                if(obs==0):
                    if(direction=='1'):
                        forward()
                    elif(direction=='0'):
                        backward()
                    elif(direction=='2'):
                        left()
                    elif(direction=='3'):
                        right()
                    else:
                        stop()
                else:
                    stop()
                
                if state!='0':
                    break
                    
#def threaded_function2(args):
    #collision()

thread = Thread(target = threaded_function, args = (10, ))
thread1 = Thread(target = threaded_function1, args = (10, ))
#thread2 = Thread(target = threaded_function2, args = (10, ))



thread1.start()
thread.start()
#thread2.start()

thread.join()
thread1.join()
#thread2.join()
print("thread finished...exiting")
                
        
