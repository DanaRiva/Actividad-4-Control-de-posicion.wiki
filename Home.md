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

Iniciamos el loop de la simulación donde se añaden los valores necesarios para el controlador, el error, se calcula la magnitud del error 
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