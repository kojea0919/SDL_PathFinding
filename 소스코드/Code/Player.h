#pragma once
#include <vector>
#include <stack>
#include "Tile.h"

using namespace std;

class Player
{
public:
	static Player& GetPlayer()
	{
		static Player p;
		return p;
	}

public:
	void Init();
	void Render();

	void UpdatePos();

	void SetPath(stack<Tile> path);
	int GetPlayerSize() const { return size; }

public:
	void SetStartTile(Tile startTile);

private:
	Player();
	~Player() {}

private:
	double xPos;
	double yPos;

	double moveSpeed;

	int size;

	struct SDL_Texture* texture;

	stack<Tile> playerPath;
};

