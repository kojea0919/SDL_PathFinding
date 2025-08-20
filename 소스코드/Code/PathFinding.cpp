#include "PathFinding.h"
#include "Engine.h"
#include "Player.h"

PathFinding::PathFinding(int initWidth, int initHeight)
	: renderPath(nullptr), map(nullptr), tileStateMap(nullptr),
	width(initWidth), height(initHeight), speedTestOn(false)
{
}

PathFinding::~PathFinding()
{
}

void PathFinding::Init(vector<vector<bool>> * mapInfo, vector<vector<Node::NodeState>>* tileStateMapInfo, 
	const Tile& startTileInfo, const Tile& targetTileInfo)
{
	if (path.size() != 0)
	{
		for (size_t rowIdx = 0; rowIdx < height; ++rowIdx)
		{
			path[rowIdx].clear();
			collisionRemovePath.clear();
		}
		path.clear();
	}

	for (size_t rowIdx = 0; rowIdx < height; ++rowIdx)
	{
		vector<Tile> temp(width, Tile(-1, -1));
		path.push_back(temp);
		collisionRemovePath.push_back(temp);

	}

	map = mapInfo;
	tileStateMap = tileStateMapInfo;
	startTile = startTileInfo;
	targetTile = targetTileInfo;

	completePathFind = false;
	canConnectPath = false;
}

void PathFinding::Render(SDL_Renderer* renderer)
{
	if (!collisionRemove)
		renderPath = &path;
	else
		renderPath = &collisionRemovePath;

	Tile curStartTile = targetTile;
	Tile curEndTile = (*renderPath)[curStartTile.rowIdx][curStartTile.colIdx];
	while (1)
	{
		int offsetX = Engine::GetEngine().GetOffsetX();
		int offsetY = Engine::GetEngine().GetOffsetY();
		int tileSize = Engine::GetEngine().GetTileWidth();

		//offset을 적용해서 선 그리기
		SDL_SetRenderDrawColor(renderer, 239, 127, 131, 255);
		
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX, curStartTile.rowIdx * tileSize + offsetY,
			curEndTile.colIdx * tileSize + offsetX, curEndTile.rowIdx * tileSize + offsetY);
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX + 1, curStartTile.rowIdx * tileSize + offsetY,
			curEndTile.colIdx * tileSize + offsetX + 1, curEndTile.rowIdx * tileSize + offsetY);
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX - 1, curStartTile.rowIdx * tileSize + offsetY,
			curEndTile.colIdx * tileSize + offsetX - 1, curEndTile.rowIdx * tileSize + offsetY);
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX + 1, curStartTile.rowIdx * tileSize + offsetY + 1,
			curEndTile.colIdx * tileSize + offsetX + 1, curEndTile.rowIdx * tileSize + offsetY + 1);
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX - 1, curStartTile.rowIdx * tileSize + offsetY - 1,
			curEndTile.colIdx * tileSize + offsetX - 1, curEndTile.rowIdx * tileSize + offsetY - 1);
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX + 1, curStartTile.rowIdx * tileSize + offsetY - 1,
			curEndTile.colIdx * tileSize + offsetX + 1, curEndTile.rowIdx * tileSize + offsetY - 1);
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX - 1, curStartTile.rowIdx * tileSize + offsetY + 1,
			curEndTile.colIdx * tileSize + offsetX - 1, curEndTile.rowIdx * tileSize + offsetY + 1);
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX, curStartTile.rowIdx * tileSize + offsetY + 1,
			curEndTile.colIdx * tileSize + offsetX, curEndTile.rowIdx * tileSize + offsetY + 1);
		SDL_RenderDrawLine(renderer, curStartTile.colIdx * tileSize + offsetX, curStartTile.rowIdx * tileSize + offsetY - 1,
			curEndTile.colIdx * tileSize + offsetX, curEndTile.rowIdx * tileSize + offsetY - 1);

		//현재 EndTiledl start인 경우 선그리기 끝
		if (curEndTile.rowIdx == startTile.rowIdx && curEndTile.colIdx == startTile.colIdx)
			break;

		//선을 그릴 시작점과 끝점을 setting
		//-----------------------------------------------------------
		curStartTile = curEndTile;
		curEndTile = (*renderPath)[curStartTile.rowIdx][curStartTile.colIdx];
		//-----------------------------------------------------------
	}
}

void PathFinding::ClearPath()
{
	completePathFind = false;
	canConnectPath = false;
}

void PathFinding::CopyPathToPlayer()
{
	vector<vector<Tile>>* targetPath = nullptr;
	if (collisionRemove)
		targetPath = &collisionRemovePath;
	else
		targetPath = &path;

	stack<Tile> pathStack;

	int curRowIdx = targetTile.rowIdx;
	int curColIdx = targetTile.colIdx;
	while (curRowIdx != - 1)
	{
		pathStack.push(Tile(curRowIdx,curColIdx));
		Tile nextTile = (*targetPath)[curRowIdx][curColIdx];
		curRowIdx = nextTile.rowIdx;
		curColIdx = nextTile.colIdx;
	}

	Player::GetPlayer().SetPath(pathStack);
}


bool PathFinding::BoundaryCheck(int rowIdx, int colIdx)
{
	if (colIdx < 0 || rowIdx >= height || rowIdx < 0 || colIdx >= width)
		return false;
	return true;
}

bool PathFinding::BoundaryAndImpossibleCheck(int rowIdx, int colIdx)
{
	if (colIdx < 0 || rowIdx >= height || rowIdx < 0 || colIdx >= width)
		return false;
	
	if (!(*map)[rowIdx][colIdx])
		return false;

	return true;
}

bool PathFinding::ConnectCheck(int curRowIdx, int curColIdx, int moveRowIdx, int moveColIdx)
{
	if ((*map)[moveRowIdx][curColIdx] || (*map)[curRowIdx][moveColIdx])
		return true;

	return false;
}

void PathFinding::RemoveCornerCollisionPath()
{
	int size = (int)path.size() - 1;

	//path에 target에서 start순으로 저장되어 있기 때문에
	//targetTile부터 시작해서 startTile까지 순회하면서 충돌 지점을 제거한다
	//-----------------------------------------------------------------------
	int curRowIdx = targetTile.rowIdx;
	int curColIdx = targetTile.colIdx;
	int startRowIdx = startTile.rowIdx;
	int startColIdx = startTile.colIdx;
	Tile curTile = targetTile;

	while (curTile.rowIdx != startRowIdx || curTile.colIdx != startColIdx)
	{
		Tile startTile = curTile;
		Tile endTile = path[startTile.rowIdx][startTile.colIdx];

		int colDiff = endTile.colIdx - startTile.colIdx;
		int rowDiff = endTile.rowIdx - startTile.rowIdx;

		//해당 경로가 수직 수평 이동인 경우에는 그대로 경로를 저장
		if (colDiff * rowDiff == 0)
			collisionRemovePath[startTile.rowIdx][startTile.colIdx] = endTile;

		//해당 경로가 대각선 이동인 경우에는 대각선 방향으로 한칸 씩 이동하면서 
		//충돌 지점이 있으면 돌아가는 경로를 저장
		else
		{
			int LoopSize = abs(rowDiff);
			rowDiff = rowDiff / abs(rowDiff);
			colDiff = colDiff / abs(colDiff);
			Tile prevTile = startTile;
			for (int i = 0; i < LoopSize; ++i)
			{
				Tile tempCurTile = Tile(prevTile.rowIdx + rowDiff,prevTile.colIdx + colDiff);
				Tile widthSearchTile = Tile(prevTile.rowIdx, prevTile.colIdx + colDiff);
				Tile heightSearchTile = Tile(prevTile.rowIdx + rowDiff, prevTile.colIdx);


				//가로 부분에 장애물이 있는 경우에는 세로로 돌아가는 경로 저장
				//--------------------------------------------------------------------
				if (BoundaryCheck(widthSearchTile.rowIdx, widthSearchTile.colIdx) &&
					!(*map)[widthSearchTile.rowIdx][widthSearchTile.colIdx])
				{
					collisionRemovePath[prevTile.rowIdx][prevTile.colIdx] = Tile(heightSearchTile.rowIdx, prevTile.colIdx);
					collisionRemovePath[heightSearchTile.rowIdx][prevTile.colIdx] = tempCurTile;
				}
				//--------------------------------------------------------------------

				//세로 부분에 장애물이 있는 경우에는 가로로 돌아가는 경로 저장
				//--------------------------------------------------------------------
				else if (BoundaryCheck(heightSearchTile.rowIdx, heightSearchTile.colIdx) &&
					!(*map)[heightSearchTile.rowIdx][heightSearchTile.colIdx])
				{
					collisionRemovePath[prevTile.rowIdx][prevTile.colIdx] = Tile(prevTile.rowIdx, widthSearchTile.colIdx);
					collisionRemovePath[prevTile.rowIdx][widthSearchTile.colIdx] = tempCurTile;
				}
				//--------------------------------------------------------------------

				//장애물이 없는 경우에는 대각선 이동 경로 저장
				//--------------------------------------------------------------------
				else
				{
					collisionRemovePath[prevTile.rowIdx][prevTile.colIdx] = tempCurTile;
				}
				//--------------------------------------------------------------------

				prevTile = tempCurTile;
			}
		}
		curTile = path[curTile.rowIdx][curTile.colIdx];
	}
	//-----------------------------------------------------------------------
}