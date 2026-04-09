#include "GridWorld.h"

// GridWorld class
void GridWorld::draw(sf::RenderWindow& window) {
    sf::RectangleShape cellShape(sf::Vector2f((float)cellSize, (float)cellSize));
    cellShape.setFillColor(sf::Color::White);
    cellShape.setOutlineThickness(1.0f);
    cellShape.setOutlineColor(sf::Color(180, 180, 180));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            cellShape.setPosition((float)(c * cellSize), (float)(r * cellSize));
            window.draw(cellShape);
        }
    }
}