#include "sensores.h"
#include "planta.h"
#include "config.h"
#include <stdlib.h>
#include <stdio.h>

int main() {
	Planta planta; 
	Leitura leitura;
	sensores_inicia();
	planta_inicia(&planta, 10.0); // Inicializa a planta com ângulo de inclinação inicial de 0 graus
	for(int i = 0; i < 1000000; i++) {
		planta_passo(&planta, 0.05, 0.0); // Simula um passo de tempo sem perturbação e sem controle
		sensor_ler(&leitura, &planta); // Lê os sensores com base no estado atual da planta
	}

	printf("Real Planta - Angulo de inclinacao: %f Graus, Velocidade angular: %fRad/s\n", planta.ang_inclinacaoGraus, planta.vel_angular);
	printf("Leitura do giroscopio: %f Rad/s\n", leitura.giro);
	printf("Leitura do acelerometro: %f Graus\n", leitura.ang_acc);
	printf("Ruido do giroscopio: %f Rad/s\n", leitura.giro - planta.vel_angular - BIAS);
	printf("Ruido do acelerometro: %f Graus\n", leitura.ang_acc - planta.ang_inclinacaoGraus);
	printf("Diferenca entre leitura do giroscopio e planta: %f Rad/s\n", leitura.giro - planta.vel_angular);
	printf("Diferenca entre leitura do acelerometro e planta: %f Graus\n", leitura.ang_acc - planta.ang_inclinacaoGraus);

	return 0;
}