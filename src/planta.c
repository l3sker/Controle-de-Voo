#include "planta.h"
#include "config.h"

void planta_inicia(Planta *planta, double ang_inicial){
	ang_inicial *= PI_C/180; /*Converte para radianos*/
	planta->vel_angular = 0; /*Começa parado*/
	planta->ang_inclinacao = ang_inicial;
}

Forca planta_empuxo(double delta){
    Forca f;
    if(delta < -DELTA_MAX){
        delta = -DELTA_MAX;
    }else if(delta > DELTA_MAX){
        delta = DELTA_MAX;
    }
    f.f1 = F_EQUIL + delta;
    f.f2 = F_EQUIL - delta;
    return f;
}