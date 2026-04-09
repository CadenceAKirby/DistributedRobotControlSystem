#pragma once
#include <SFML/Graphics.hpp>

class GridWorld {
    int rows;
    int cols;
    int cellSize;
    
public:

    GridWorld(int rows, int cols, int cellSize) : rows(rows), cols(cols), cellSize(cellSize) {}

    void draw(sf::RenderWindow& window);

    int getCellSize() const { return cellSize; }

};