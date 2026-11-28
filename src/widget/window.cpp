#include "widget/window.h"

#include "core/logger.h"
#include "widget/DemoScenario.h"
#include "widget/widget.h"



//Constructor del RRTWindow, llama al contructor base QWidget *parent
//para inicializar con su posible padre (normalmente nullptr)
RRTWindow::RRTWindow(QWidget *parent)
    : RRTWindow("data/escenario1.in", "data/obstaculos1.in", parent)
{
}

RRTWindow::RRTWindow(const std::string& scenarioPath,
                     const std::string& obstaclesPath,
                     QWidget *parent)
    : QMainWindow(parent)
{
    LOG_INFO("Construyendo ventana principal del visualizador RRT");
    setWindowTitle("RRT");//Titulo de la ventana

    //Se crea un RRTWidget y se pone como "central widget"
    auto *w = new RRTWidget(this);
    setCentralWidget(w);
    //al construir el RRTWidget se inicializan las estructuras (arbol),
    //se crea y configura el QTimer interno para llamar periodicamente a growTree
    //al mostrar el widget (show) se hace el llamado a initializeGL, resize y paint en el ciclo del render
    //En conclusión SE INICIA Y EJECUTA EL SISTEMA DEL RRT y aque RRTWidget corre el tempoizador que le
    //permite crecer al arbol

    //AMGL// en DemoScenario.h estan las consiguraciones
    // posicion inicial
    // vectorces de velocidad
    // posiciones de origen
    // posiciones de meta
    // parametros RTT
    configureDemoScenario(w, scenarioPath, obstaclesPath);

    resize(500, 500);
    LOG_SUCCESS("Ventana principal inicializada: tamano=500x500");
}
