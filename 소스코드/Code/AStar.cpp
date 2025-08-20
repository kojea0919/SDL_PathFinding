#include "AStar.h"
#include "PathFinding.h"

AStar::AStar(int initWidth, int initHeight)
	: PathFinding(initWidth,initHeight)
{
}

void AStar::Init(vector<vector<bool>>* mapInfo,vector<vector<Node::NodeState>> * tileStateMapInfo, const Tile& startPosInfo, const Tile& targetPosInfo)
{
	PathFinding::Init(mapInfo,tileStateMapInfo, startPosInfo, targetPosInfo);

	//openList초기화
	//----------------------------------------------
	while (!openList.empty())
	{
		openList.pop();
	}

	double heuristic = ComputeEuclideanHeuristic(startTile.rowIdx, startTile.colIdx, targetTile.rowIdx, targetTile.colIdx);
	shared_ptr<Node> startNode = make_shared<Node>(Node::NodeState::start, startTile.rowIdx, startTile.colIdx);
	openList.push(make_pair(heuristic,startNode));
	//----------------------------------------------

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

bool AStar::FindStep()
{
	//탐색할 노드가 없는 경우 return;
	if (openList.empty())
	{
		canConnectPath = false;
		completePathFind = true;
		return true;
	}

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

		if(!speedTestOn)
			RemoveCornerCollisionPath();
		return true;
	}
	//---------------------------------------------------

	//현재 타일에서 8방향을 탐색하고
	//해당 방향 타일이 openList에 push가 가능한 상태면
	//heuristic값을 계산하여 openList에 저장
	//---------------------------------------------------
	int curNodeColIdx = curNode->colIdx;
	int curNodeRowIdx = curNode->rowIdx;
	for (size_t idx = 0; idx < 8; ++idx)
	{
		int moveResultColIdx = curNodeColIdx + dir[idx].colIdx;
		int moveResulRowIdx = curNodeRowIdx + dir[idx].rowIdx;


		//경계선 검사 실패시 다음 방향 탐색
		if (!BoundaryCheck(moveResulRowIdx, moveResultColIdx))
			continue;

		//대각선 이동이 불가능 경우 다음 방향 탐색
		//ex
		//		o x o
		//		o * x
		//		o o o    x가 impossible인데 우상단으로 이동하려는경우
		if (!ConnectCheck(curNodeRowIdx, curNodeColIdx, moveResulRowIdx, moveResultColIdx))
			continue;

		if ((*map)[moveResulRowIdx][moveResultColIdx])
		{
			double newDist = distanceVec[curNodeRowIdx][curNodeColIdx] + dirWeight[idx];

			//이전 까지의 경로가 거리가 길면 새로운 경로로 바꿔주기
			if (distanceVec[moveResulRowIdx][moveResultColIdx] > newDist)
			{
				distanceVec[moveResulRowIdx][moveResultColIdx] = newDist;
				path[moveResulRowIdx][moveResultColIdx] = Tile(curNodeRowIdx,curNodeColIdx);
			}

			//이번 타일이 openList에 없는 경우 Node를 생성해서 openList에 저장
			if (!isInOpenList[moveResulRowIdx][moveResultColIdx])
			{
				isInOpenList[moveResulRowIdx][moveResultColIdx] = true;
				
				double neighborHeuristic = ComputeEuclideanHeuristic(moveResulRowIdx, moveResultColIdx,
					targetTile.rowIdx, targetTile.colIdx);

				shared_ptr<Node> newNode = make_shared<Node>(Node::NodeState::readytovisited, moveResulRowIdx, moveResultColIdx);
				openList.push(make_pair(newDist + neighborHeuristic, newNode));

				if((*tileStateMap)[moveResulRowIdx][moveResultColIdx] == Node::NodeState::possible)
					(*tileStateMap)[moveResulRowIdx][moveResultColIdx] = Node::NodeState::readytovisited;
			}
		}
	}

	if ((*tileStateMap)[curNodeRowIdx][curNodeColIdx] == Node::NodeState::readytovisited)
		(*tileStateMap)[curNodeRowIdx][curNodeColIdx] = Node::NodeState::visited;

	return false;
}
