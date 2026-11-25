#pragma once
#include <vector>
#include <QVector3D>
#include <QString>

struct Triangle {
    QVector3D v0, v1, v2;
};

std::vector<Triangle> loadStl(const QString& filename);
