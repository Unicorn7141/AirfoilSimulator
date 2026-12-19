// Placeholder Qt entry point: shows a single button and does not use the core
// library yet. Built only when AIRFOIL_BUILD_GUI=ON.

#include <QApplication>
#include <QPushButton>

int main(int argc, char *argv[]) {
    QApplication a(argc, argv);
    QPushButton button("Hello world!", nullptr);
    button.resize(200, 100);
    button.show();
    return QApplication::exec();
}
