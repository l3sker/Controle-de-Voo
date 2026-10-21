#include "raylib.h"

int main(void){

    initWindow(800, 600, "simulação do Drone" );
    //Taxa de quadros por segundo
    SetTargetFPS(60);

    do{
        BegginDrawing();
        ClearBackground(GREEN);

        DrawText("simulação do Drone", 250, 40, 30, RAYWHITE);
    } while(!WindowShouldClose());
    

    return 0;
}