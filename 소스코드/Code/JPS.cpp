#include "JPS.h"
#include "Engine.h"
#include <math.h>

Jps::Jps(int initWidth, int initHeight)
	: PathFinding(initWidth, initHeight)
{
	searchDirInfoVec.assign(8,vector<Dir>(4));

	vector<Dir> temp = { Dir::TOP,Dir::RIGHTTOP,Dir::BOTTOM,Dir::RIGHTBOTTOM };
	searchDirInfoVec[Dir::RIGHT] = temp;
	temp.clear();

	temp = { Dir::TOP,Dir::LEFTTOP,Dir::BOTTOM,Dir::LEFTBOTTOM };
	searchDirInfoVec[Dir::LEFT] = temp;
	temp.clear();

	temp = { Dir::LEFT, Dir::LEFTTOP, Dir::RIGHT, Dir::RIGHTTOP };
	searchDirInfoVec[Dir::TOP] = temp;
	temp.clear();

	temp = { Dir::LEFT, Dir::LEFTBOTTOM, Dir::RIGHT, Dir::RIGHTBOTTOM };
	searchDirInfoVec[Dir::BOTTOM] = temp;
	temp.clear();

	temp = { Dir::LEFT, Dir::LEFTTOP, Dir::BOTTOM, Dir::RIGHTBOTTOM };
	searchDirInfoVec[Dir::RIGHTTOP] = temp;
	temp.clear();

	temp = { Dir::RIGHT, Dir::RIGHTTOP, Dir::BOTTOM, Dir::LEFTBOTTOM };
	searchDirInfoVec[Dir::LEFTTOP] = temp;
	temp.clear();

	temp = { Dir::TOP, Dir::RIGHTTOP, Dir::LEFT, Dir::LEFTBOTTOM };
	searchDirInfoVec[Dir::RIGHTBOTTOM] = temp;
	temp.clear();

	temp = { Dir::RIGHT, Dir::RIGHTBOTTOM, Dir::TOP, Dir::LEFTTOP };
	searchDirInfoVec[Dir::LEFTBOTTOM] = temp;
}

void Jps::Init(vector<vector<bool>>* mapInfo, vector<vector<Node::NodeState>>* tileStateMapInfo,
	const Tile& startPosInfo, const Tile& targetPosInfo)
{
	//초기화 작업
	PathFinding::Init(mapInfo, tileStateMapInfo, startPosInfo, targetPosInfo);

	while (!openList.empty())
	{
		openList.pop();
	}
	double heuristic = ComputeEuclideanHeuristic(startTile.rowIdx, startTile.colIdx, targetTile.rowIdx, targetTile.colIdx);
	shared_ptr<Node> startNode = make_shared<Node>(Node::NodeState::start, startTile.rowIdx, startTile.colIdx);
	openList.push(make_pair(heuristic, startNode));

	if (isInOpenList.size() != 0)
	{
		for (int rowIdx = 0; rowIdx < height; ++rowIdx)
		{
			isInOpenList[rowIdx].clear();
			distanceVec[rowIdx].clear();
		}
		isInOpenList.clear();
		distanceVec.clear();
	}

	for (int rowIdx = 0; rowIdx < height; ++rowIdx)
	{
		vector<double> tempDist(width, 0x6FFFFFF);
		distanceVec.push_back(tempDist);

		vector<bool> tempBool(width, false);
		isInOpenList.push_back(tempBool);
	}

	distanceVec[startTile.rowIdx][startTile.colIdx] = 0;
	isInOpenList[startTile.rowIdx][startTile.colIdx] = true;

	map = mapInfo;
}

bool Jps::FindStep()
{
	//탐색할 노드가 없는 경우 return;
	//---------------------------------------------------
	if (openList.empty())
	{
		canConnectPath = false;
		completePathFind = true;
		return true;
	}
	//---------------------------------------------------

	//openList에서 heuristic값이 가장 작은 노드를 꺼낸다.
	//---------------------------------------------------
	pair<double, shared_ptr<Node>> curPair = openList.top();
	openList.pop();
	shared_ptr<Node> curNode = curPair.second;
	//---------------------------------------------------

	//꺼낸 노드가 도착 노드면 길찾기 끝
	//---------------------------------------------------
	if (curNode->rowIdx == targetTile.rowIdx && curNode->colIdx == targetTile.colIdx)
	{
		canConnectPath = true;
		completePathFind = true;

		if (!speedTestOn)
			RemoveCornerCollisionPath();
		return true;
	}
	//---------------------------------------------------


	//현재 노드에서 8방향 모두 탐색해서
	//해당 방향으로 Jump가 가능한(모서리) 노드가 있는지 확인 후
	//존재하는 경우 openList에 push해준다.
	////---------------------------------------------------
	int curNodeColIdx = curNode->colIdx;
	int curNodeRowIdx = curNode->rowIdx;

	//start노드인 경우에는 8방향 모두 Search
	if (curNodeColIdx == startTile.colIdx && curNodeRowIdx == startTile.rowIdx)
	{
		JumpWidthHeight(curNodeRowIdx,curNodeColIdx, Dir::RIGHT);
		JumpWidthHeight(curNodeRowIdx,curNodeColIdx, Dir::LEFT);
		JumpWidthHeight(curNodeRowIdx,curNodeColIdx, Dir::TOP);
		JumpWidthHeight(curNodeRowIdx,curNodeColIdx, Dir::BOTTOM);
		JumpDiagonal(curNodeRowIdx,curNodeColIdx, Dir::RIGHTTOP,Dir::TOP,Dir::RIGHT);
		JumpDiagonal(curNodeRowIdx,curNodeColIdx, Dir::RIGHTBOTTOM, Dir::BOTTOM, Dir::RIGHT);
		JumpDiagonal(curNodeRowIdx,curNodeColIdx, Dir::LEFTTOP, Dir::TOP, Dir::LEFT);
		JumpDiagonal(curNodeRowIdx,curNodeColIdx, Dir::LEFTBOTTOM, Dir::BOTTOM, Dir::LEFT);
		return false;
	}

	//현재 경로상 부모의 index값
	//------------------------------------------
	Tile parentTile = path[curNodeRowIdx][curNodeColIdx];
	int parentRowIdx = parentTile.rowIdx;
	int parentColIdx = parentTile.colIdx;
	//------------------------------------------

	int topRowIdx = curNodeRowIdx - 1;
	int bottomRowIdx = curNodeRowIdx + 1;
	int rightColIdx = curNodeColIdx + 1;
	int leftColIdx = curNodeColIdx - 1;

	//부모로부터 이동 방향
	//------------------------------------------
	int diffRow = parentRowIdx - curNodeRowIdx;
	int diffCol = parentColIdx - curNodeColIdx;
	//------------------------------------------

	//가지 치기
	//부모로부터 Left방향에서 온 경우
	if (diffCol > 0 && diffRow == 0)
	{
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::LEFT);
		
		if (BoundaryCheck(topRowIdx, curNodeColIdx) && (*tileStateMap)[topRowIdx][curNodeColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTTOP, Dir::TOP, Dir::LEFT);
		}
		if (BoundaryCheck(bottomRowIdx, curNodeColIdx) && (*tileStateMap)[bottomRowIdx][curNodeColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTBOTTOM, Dir::BOTTOM, Dir::LEFT);
		}
	}
	//부모로부터 Right방향에서 온 경우
	else if (diffCol < 0 && diffRow == 0)
	{
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::RIGHT);

		if (BoundaryCheck(topRowIdx, curNodeColIdx) && (*tileStateMap)[topRowIdx][curNodeColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTTOP, Dir::TOP, Dir::RIGHT);
		}
		if (BoundaryCheck(bottomRowIdx, curNodeColIdx) && (*tileStateMap)[bottomRowIdx][curNodeColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTBOTTOM, Dir::BOTTOM, Dir::RIGHT);
		}
	}
	//부모로부터 Top방향에서 온 경우
	else if (diffCol == 0 && diffRow > 0)
	{
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::TOP);

		if (BoundaryCheck(curNodeRowIdx, leftColIdx) && (*tileStateMap)[curNodeRowIdx][leftColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTTOP, Dir::TOP, Dir::LEFT);
		}

		if (BoundaryCheck(curNodeRowIdx, rightColIdx) && (*tileStateMap)[curNodeRowIdx][rightColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTTOP, Dir::TOP, Dir::RIGHT);
		}
	}
	//부모로부터 Bottom방향에서 온 경우
	else if (diffCol == 0 && diffRow < 0)
	{
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::BOTTOM);

		if (BoundaryCheck(curNodeRowIdx, leftColIdx) && (*tileStateMap)[curNodeRowIdx][leftColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTBOTTOM, Dir::BOTTOM, Dir::LEFT);
		}

		if (BoundaryCheck(curNodeRowIdx, rightColIdx) && (*tileStateMap)[curNodeRowIdx][rightColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTBOTTOM, Dir::BOTTOM, Dir::RIGHT);
		}
	}
	//부모로부터 LeftTop방향에서 온 경우
	else if (diffCol > 0 && diffRow > 0)
	{
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::LEFT);
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::TOP);
		JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTTOP, Dir::TOP, Dir::LEFT);

		if (BoundaryCheck(curNodeRowIdx, rightColIdx) && (*tileStateMap)[curNodeRowIdx][rightColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTTOP, Dir::TOP, Dir::RIGHT);
		}

		if (BoundaryCheck(bottomRowIdx, curNodeColIdx) && (*tileStateMap)[bottomRowIdx][curNodeColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTBOTTOM, Dir::BOTTOM, Dir::LEFT);
		}
	}
	//부모로부터 LeftBottom방향에서 온 경우
	else if (diffCol > 0 && diffRow < 0)
	{
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::LEFT);
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::BOTTOM);
		JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTBOTTOM, Dir::BOTTOM, Dir::LEFT);

		if (BoundaryCheck(curNodeRowIdx, rightColIdx) && (*tileStateMap)[curNodeRowIdx][rightColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTBOTTOM, Dir::BOTTOM, Dir::RIGHT);
		}

		if (BoundaryCheck(topRowIdx, curNodeColIdx) && (*tileStateMap)[topRowIdx][curNodeColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTTOP, Dir::TOP, Dir::LEFT);
		}
	}
	//부모로부터 RightTop방향에서 온 경우
	else if (diffCol < 0 && diffRow > 0)
	{
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::RIGHT);
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::TOP);
		JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTTOP, Dir::TOP, Dir::RIGHT);

		if (BoundaryCheck(curNodeRowIdx, leftColIdx) && (*tileStateMap)[curNodeRowIdx][leftColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTTOP, Dir::TOP, Dir::LEFT);
		}

		if (BoundaryCheck(bottomRowIdx, curNodeColIdx) && (*tileStateMap)[bottomRowIdx][curNodeColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTBOTTOM, Dir::BOTTOM, Dir::RIGHT);
		}
	}
	//부모로부터 RightBottom방향에서 온 경우
	else if (diffCol < 0 && diffRow < 0)
	{
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::RIGHT);
		JumpWidthHeight(curNodeRowIdx, curNodeColIdx, Dir::BOTTOM);
		JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTBOTTOM, Dir::BOTTOM, Dir::RIGHT);

		if (BoundaryCheck(curNodeRowIdx, leftColIdx) && (*tileStateMap)[curNodeRowIdx][leftColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::LEFTBOTTOM, Dir::BOTTOM, Dir::LEFT);
		}

		if (BoundaryCheck(topRowIdx, curNodeColIdx) && (*tileStateMap)[topRowIdx][curNodeColIdx] == Node::NodeState::impossible)
		{
			JumpDiagonal(curNodeRowIdx, curNodeColIdx, Dir::RIGHTTOP, Dir::TOP, Dir::RIGHT);
		}
	}	

	if ((*tileStateMap)[curNodeRowIdx][curNodeColIdx] == Node::NodeState::readytovisited)
		(*tileStateMap)[curNodeRowIdx][curNodeColIdx] = Node::NodeState::visited;

	return false;
}

void Jps::JumpWidthHeight(int curRowIdx, int curColIdx, Dir curDir)
{
	Tile nextTile = SearchTiles(curRowIdx,curColIdx, curDir);
	if (nextTile.colIdx != -1 && !isInOpenList[nextTile.rowIdx][nextTile.colIdx])
	{
		path[nextTile.rowIdx][nextTile.colIdx] = Tile(curRowIdx, curColIdx);
		InsertOpenList(nextTile.rowIdx, nextTile.colIdx);

		if ((*tileStateMap)[nextTile.rowIdx][nextTile.colIdx] == Node::NodeState::possible)
			(*tileStateMap)[nextTile.rowIdx][nextTile.colIdx] = Node::NodeState::readytovisited;
	}
}

void Jps::JumpDiagonal(int curRowIdx, int curColIdx, Dir curDir, Dir rowDir, Dir colDir)
{
	Tile nextTile = SearchTilesDiagonal(curRowIdx, curColIdx, curDir,rowDir,colDir);
	if (nextTile.colIdx != -1 && !isInOpenList[nextTile.rowIdx][nextTile.colIdx])
	{
		path[nextTile.rowIdx][nextTile.colIdx] = Tile(curRowIdx, curColIdx);
		InsertOpenList(nextTile.rowIdx, nextTile.colIdx);

		if ((*tileStateMap)[nextTile.rowIdx][nextTile.colIdx] == Node::NodeState::possible)
			(*tileStateMap)[nextTile.rowIdx][nextTile.colIdx] = Node::NodeState::readytovisited;
	}
}

Tile Jps::SearchTiles(int curRowIdx, int curColIdx, Dir curDir)
{
	vector<Dir> dirArr;
	dirArr = searchDirInfoVec[(int)curDir];

	//해당 방향 타일이 존재하는 동안 해당 방향으로 계속 타고 들어가기
	int moveResultRowIdx = curRowIdx + dir[(int)curDir].rowIdx;
	int moveResultColIdx = curColIdx + dir[(int)curDir].colIdx;
	while (1)
	{

		//해당 방향 타일이 없거나 impossible이면 dummy Tile반환
		//------------------------------------------------
		if (!BoundaryCheck(moveResultRowIdx, moveResultColIdx) || !(*map)[moveResultRowIdx][moveResultColIdx])
			return Tile(-1, -1);
		//------------------------------------------------

		//해당 타일이 Target인 경우 TargetTile반환
		if (moveResultColIdx == targetTile.colIdx && moveResultRowIdx == targetTile.rowIdx)
			return targetTile;

		Tile dir1ResultTile = Tile(moveResultRowIdx + dir[(int)dirArr[0]].rowIdx, moveResultColIdx + dir[(int)dirArr[0]].colIdx);
		Tile dir2ResultTile = Tile(moveResultRowIdx + dir[(int)dirArr[1]].rowIdx, moveResultColIdx + dir[(int)dirArr[1]].colIdx);

		//모서리 판별 성공시 해당 타일을 반환
		//------------------------------------------------
		if (BoundaryCheck(dir1ResultTile.rowIdx, dir1ResultTile.colIdx) && BoundaryCheck(dir2ResultTile.rowIdx, dir2ResultTile.colIdx))
		{
			if ((*tileStateMap)[dir1ResultTile.rowIdx][dir1ResultTile.colIdx] == Node::NodeState::impossible &&
				(*tileStateMap)[dir2ResultTile.rowIdx][dir2ResultTile.colIdx] != Node::NodeState::impossible)
			{
				return Tile(moveResultRowIdx, moveResultColIdx);
			}
		}
		//------------------------------------------------


		Tile dir3ResultTile = Tile(moveResultRowIdx + dir[(int)dirArr[2]].rowIdx, moveResultColIdx + dir[(int)dirArr[2]].colIdx);
		Tile dir4ResultTile = Tile(moveResultRowIdx + dir[(int)dirArr[3]].rowIdx, moveResultColIdx + dir[(int)dirArr[3]].colIdx);

		//모서리 판별 성공시 해당 타일을 반환
		//------------------------------------------------

		if (BoundaryCheck(dir3ResultTile.rowIdx, dir3ResultTile.colIdx) && BoundaryCheck(dir4ResultTile.rowIdx, dir4ResultTile.colIdx))
		{
			if ((*tileStateMap)[dir3ResultTile.rowIdx][dir3ResultTile.colIdx] == Node::NodeState::impossible &&
				(*tileStateMap)[dir4ResultTile.rowIdx][dir4ResultTile.colIdx] != Node::NodeState::impossible)
			{
				return Tile(moveResultRowIdx, moveResultColIdx);
			}
		}
		//------------------------------------------------

		moveResultRowIdx += dir[(int)curDir].rowIdx;
		moveResultColIdx += dir[(int)curDir].colIdx;
	}
	return Tile(-1, -1);
}

Tile Jps::SearchTilesDiagonal(int curRowIdx, int curColIdx, Dir curDir, Dir curRowDir, Dir curColDir)
{
	vector<Dir> dirArr;
	dirArr = searchDirInfoVec[(int)curDir];

	//왼쪽 아래 노드가 존재하는 동안 계속 타고 들어가기
	while (1)
	{
		//왼쪽 아래로 이동이 불가능하면 nullptr반환
		//-------------------------------------

		//공간을 넘어가는 경우
		Tile curRowDirTile = Tile(curRowIdx + dir[curDir].rowIdx, curColIdx);
		Tile curColDirTile = Tile(curRowIdx, curColIdx + dir[curDir].colIdx);

		if (!BoundaryCheck(curRowDirTile.rowIdx, curRowDirTile.colIdx) || !BoundaryCheck(curColDirTile.rowIdx, curColDirTile.colIdx))
			return Tile(-1, -1);

		if(!(*map)[curRowDirTile.rowIdx][curRowDirTile.colIdx] && !(*map)[curColDirTile.rowIdx][curColDirTile.colIdx])
			return Tile(-1, -1);

		Tile curSearchTile = Tile(curRowIdx + dir[curDir].rowIdx, curColIdx + dir[curDir].colIdx);
		if ((*tileStateMap)[curSearchTile.rowIdx][curSearchTile.colIdx] == Node::NodeState::impossible)
			return Tile(-1, -1);

		//왼쪽 아래 노드가 TargetNode인 경우 TargetNode반환
		if (curSearchTile.rowIdx == targetTile.rowIdx && curSearchTile.colIdx == targetTile.colIdx)
			return targetTile;


		int moveResultRowIdx = curRowIdx + dir[(int)curDir].rowIdx;
		int moveResultColIdx = curColIdx + dir[(int)curDir].colIdx;

		//현재 탐색중인 방향에서 모서리 검출
		//-------------------------------------
		//우상향으로 탐색 중인 상황을 가정했을 때
		//우측 타일이 막혔고 우하단 타일이 이동 가능한 경우 ||
		//상단 타일이 막혔고 좌상단 타일이 이동 가능한 경우
		// O O O             O X O
		// O * X  이거나     O * O   인 경우
		// O O O             O O O 

		Tile dir1ResultTile = Tile(moveResultRowIdx + dir[(int)dirArr[0]].rowIdx, moveResultColIdx + dir[(int)dirArr[0]].colIdx);
		Tile dir2ResultTile = Tile(moveResultRowIdx + dir[(int)dirArr[1]].rowIdx, moveResultColIdx + dir[(int)dirArr[1]].colIdx);
		
		//case
		// O O O
		// O * X
		// O O O
		if (BoundaryCheck(dir2ResultTile.rowIdx, dir2ResultTile.colIdx) && BoundaryCheck(dir1ResultTile.rowIdx, dir1ResultTile.colIdx) &&
			(*tileStateMap)[dir1ResultTile.rowIdx][dir1ResultTile.colIdx] == Node::NodeState::impossible &&
			(*tileStateMap)[dir2ResultTile.rowIdx][dir2ResultTile.colIdx] != Node::NodeState::impossible)
		{
			return Tile(moveResultRowIdx, moveResultColIdx);
		}

		//case
		// O X O
		// O * O
		// O O O
		Tile dir3ResultTile = Tile(moveResultRowIdx + dir[(int)dirArr[2]].rowIdx, moveResultColIdx + dir[(int)dirArr[2]].colIdx);
		Tile dir4ResultTile = Tile(moveResultRowIdx + dir[(int)dirArr[3]].rowIdx, moveResultColIdx + dir[(int)dirArr[3]].colIdx);

		if (BoundaryCheck(dir4ResultTile.rowIdx, dir4ResultTile.colIdx) && BoundaryCheck(dir3ResultTile.rowIdx, dir3ResultTile.colIdx) &&
			(*tileStateMap)[dir3ResultTile.rowIdx][dir3ResultTile.colIdx] == Node::NodeState::impossible &&
			(*tileStateMap)[dir4ResultTile.rowIdx][dir4ResultTile.colIdx] != Node::NodeState::impossible)
		{
			return Tile(moveResultRowIdx, moveResultColIdx);
		}

		//-------------------------------------


		//위에서 모서리 검출이 해당 방향의 가로와 세로 부분을 탐색
		//우상향인 경우에는 위와 오른쪽 탐색
		//-------------------------------------
		Tile searchTile = SearchTiles(moveResultRowIdx, moveResultColIdx, curRowDir);
		if (searchTile.rowIdx != -1)
		{
			return Tile(moveResultRowIdx, moveResultColIdx);
		}

		searchTile = SearchTiles(moveResultRowIdx, moveResultColIdx, curColDir);
		if (searchTile.rowIdx != -1)
		{
			return Tile(moveResultRowIdx, moveResultColIdx);
		}
		//-------------------------------------

		curRowIdx += dir[(int)curDir].rowIdx;
		curColIdx += dir[(int)curDir].colIdx;
	}

	return Tile(-1,-1);
}

void Jps::InsertOpenList(int rowIdx, int colIdx)
{
	double hueristic = ComputeEuclideanHeuristic(rowIdx,colIdx,targetTile.rowIdx,targetTile.colIdx);

	Tile parentTile = path[rowIdx][colIdx];

	int parentRowIdx = parentTile.rowIdx;
	int parentColIdx = parentTile.colIdx;

	double dist = ComputeEuclideanHeuristic(rowIdx, colIdx, parentRowIdx, parentColIdx);

	//start -> 현재까지의 distance와
	//현재 부모 노드를 통해서 오는 distance값을 비교해서 작은 값으로 대체
	//-----------------------------------------------------------------------------------
	if (distanceVec[rowIdx][colIdx] > distanceVec[parentRowIdx][parentColIdx] + dist)
		distanceVec[rowIdx][colIdx] = distanceVec[parentRowIdx][parentColIdx] + dist;
	//-----------------------------------------------------------------------------------

	shared_ptr<Node> newNode = make_shared<Node>(Node::NodeState::readytovisited, rowIdx, colIdx);
	openList.push(pair<double, shared_ptr<Node>>(hueristic + distanceVec[rowIdx][colIdx], newNode));

	isInOpenList[rowIdx][colIdx] = true;
}