# Actividad 4 - Control de posición
Dana Marian Rivera Oropeza - A00830027 \
Daniela Berenice Hernández de Vicente - A01735346 \
Alejandro Armenta Arellano - A01734879

Iniciamos limpiando la pantalla y eliminando las variables anteriores, después generamos los vectores para el tiempo de la simulación, de igual manera definimos el valor de muestreo para la simulación
``` matlab
clear all
close all
clc

tf=15;            
ts=0.1;           
t=0:ts:tf;        
N= length(t);
```

Definimos las condiciones iniciales de la posición del carro, la posición inicial y finalmente definimos las posiciones del punto de control de manera que coincidan.
``` matlab
x..1(1)=0;  
y1(1)=0;  
phi(1)=0; 

hxd=10;
hyd=9;

hx(1)= x1(1);       
hy(1)= y1(1);
```

Iniciamos el loop de la simulación donde se añaden los valores necesarios para el controlador, el error, se calcula la magnitud del error y se crean las matrices de error, la jacobiana y la de ganancias, se aplica la ley de control y se calcula la velocidad angular y lineal y finalmente se aplica el control usando la integración de la velocidad angular
``` matlab
for k=1:N 

    hxe(k)=hxd-hx(k);
    hye(k)=hyd-hy(k);
    
    he= [hxe(k);hye(k)];

    Error(k)= sqrt(hxe(k)^2 +hye(k)^2);

    J=[cos(phi(k)) -sin(phi(k));... 
       sin(phi(k)) cos(phi(k))];

    K=[0.5 0;...
       0 0.5];

    qpRef= pinv(J)*K*he;

    v(k)= qpRef(1);   
    w(k)= qpRef(2);   

    phi(k+1)=phi(k)+w(k)*ts; 

    xp1=v(k)*cos(phi(k)); 
    yp1=v(k)*sin(phi(k));

    x1(k+1)=x1(k)+ ts*xp1; 
    y1(k+1)=y1(k)+ ts*yp1; 

    hx(k+1)=x1(k+1); 
    hy(k+1)=y1(k+1);
    
end
```

Definimos los valores de la gráfica de fondo que sirve como plano de referencia para la trayectoria que describe el robot 
``` matlab
scene=figure;  
set(scene,'Color','white'); 
set(gca,'FontWeight','bold') ;
sizeScreen=get(0,'ScreenSize'); 
set(scene,'position',sizeScreen); 
camlight('headlight'); 
axis equal; 
grid on; 
box on; 
xlabel('x(m)'); ylabel('y(m)'); zlabel('z(m)'); 

view([-0.1 35]); 
axis([-8 8 -8 8 0 1]); 

scale = 4;
MobileRobot;
H1=MobilePlot(x1(1),y1(1),phi(1),scale);hold on;

H2=plot3(hx(1),hy(1),0,'r','lineWidth',2);
H3=plot3(hxd,hyd,0,'bo','lineWidth',2); 
H4=plot3(hx(1),hy(1),0,'go','lineWidth',2)
```

Definimos los pasos para el recorrido de la simulación y con esto se inicia el ciclo que va a posicionar al robot en cada uno de los pasos 
``` matlab
step=1;

for k=1:step:N

    delete(H1);    
    delete(H2);
    
    H1=MobilePlot(x1(k),y1(k),phi(k),scale);
    H2=plot3(hx(1:k),hy(1:k),zeros(1,k),'r','lineWidth',2);
    
    pause(ts);

end
```

Por último nos regresa una figura con tres gráficas que nos muestran las velocidades angular y lineal durante el recorrido, de igual manera nos muestra las variaciones en el error
``` matlab
graph=figure; 
set(graph,'position',sizeScreen); 
subplot(311)
subplot(311)
plot(t,v,'b','LineWidth',2),grid('on'),xlabel('Tiempo[s]'),ylabel('m/s'),legend('Velocidad Lineal (v)');
subplot(312)
plot(t,w,'g','LineWidth',2),grid('on'),xlabel('Tiempo[s]'),ylabel('[rad/s]'),legend('Velocidad Angular (w)');
subplot(313)
plot(t,Error,'r','LineWidth',2),grid('on'),xlabel('Tiempo[s]'),ylabel('[metros]'),legend('Error de posición (m)');


## Resultados
### a) (1, 2) 
### b) (3, 7) 
### c) (6, 0)   
### d) (-4, 5)   
### e) (-6, 0)  
### f) (-1, 0)  
### g) (-7, -7)   
### h) (-2, -4)   
### i) (- 0.5, -0.5) 
### j) (1, -3)  
### k) (3, -5) 
### l) (8, 0) 
### m) (0, -3)   
### n) (0, 9)  
### ñ) (0, -1)   
### o) (-5, -10)   
### p) (7, -7)   
### q) (3, -1)  
### r) (- 10, -10)   
### s) (10, 9)