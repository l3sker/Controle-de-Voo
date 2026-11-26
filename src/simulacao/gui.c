#include "raylib.h"

int main(void){

    InitWindow(800, 600, "simulação do Drone" );
    //Taxa de quadros por segundo
    SetTargetFPS(60);
    //Desenho da janela 
    do{
        BeginDrawing();
        ClearBackground(WHITE);
        DrawText("simulação do Drone", 250, 40, 30, BLACK);
        EndDrawing();
    } while(!WindowShouldClose());

    CloseWindow();
    return 0;

}