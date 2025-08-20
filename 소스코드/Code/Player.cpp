#include "Player.h"
#include "Engine.h"
#include "SDL.h"


Player::Player()
	: xPos(0), yPos(0), moveSpeed(0.1), texture(nullptr)
{
	size = Engine::GetEngine().GetTileHeight();
}

void Player::Init()
{
	SDL_Surface* playerSurface = SDL_LoadBMP("player.bmp");
	
	texture = SDL_CreateTextureFromSurface(Engine::GetEngine().GetRenderer(), playerSurface);

	SDL_FreeSurface(playerSurface);
}

void Player::Render()
{
	SDL_Rect rect = { (int)xPos, (int)yPos, size, size };
	SDL_RenderCopy(Engine::GetEngine().GetRenderer(), texture, nullptr, &rect);
}

void Player::UpdatePos()
{
	if (playerPath.empty())
		return;

	int centerXPos = int(xPos + size / 2);
	int centerYPos = int(yPos + size / 2);

	int playerRowIdx = centerYPos / size;
	int playerColIdx = centerXPos / size;

	Tile curTile = playerPath.top();
	int targetRowIdx = curTile.rowIdx;
	int targetColIdx = curTile.colIdx;
	double tileYPos = curTile.rowIdx * size;
	double tileXPos = curTile.colIdx * size;

	double rowDiff = tileYPos - yPos;
	double colDiff = tileXPos - xPos;

	if (abs(rowDiff) < 1 && abs(colDiff) < 1)
	{
		//여기서 값 조절 해줘야함*********
		playerPath.pop();
		xPos = tileXPos;
		yPos = tileYPos;
		return;
	}

	//플레이어가 이동해야 하는 방향 계산
	int rowDir;
	if (abs(tileYPos - yPos) < 0.1)
		rowDir = 0;
	else if (tileYPos - yPos < 0)
		rowDir = -1;
	else
		rowDir = 1;

	int colDir;
	if (abs(tileXPos - xPos) < 0.1)
		colDir = 0;
	else if (tileXPos - xPos < 0)
		colDir = -1;
	else
		colDir = 1;

	double newPosX = xPos;
	double newPosY = yPos;

	if (rowDir * colDir == 0)
	{
		newPosX += colDir * moveSpeed;
		newPosY += rowDir * moveSpeed;
	}
	else
	{
		newPosX += colDir * moveSpeed / 1.4;
		newPosY += rowDir * moveSpeed / 1.4;
	}

	//새로 이동한 좌표에 대한 충돌처리
	//----------------------------------------------
	//주변 8개의 Tile과 충돌처리를 한다.	
	if (!Engine::GetEngine().PlayerCollisionCheck(centerXPos, centerYPos))
		return;

	xPos = newPosX;
	yPos = newPosY;
	//----------------------------------------------
}

void Player::SetPath(stack<Tile> path)
{
	playerPath = path;
}

void Player::SetStartTile(Tile startTile)
{
	xPos = startTile.colIdx * Engine::GetEngine().GetTileWidth();
	yPos = startTile.rowIdx * Engine::GetEngine().GetTileHeight();

}