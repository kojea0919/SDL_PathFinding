#include "Dijkstra.h"

Dijkstra::Dijkstra(int initWidth, int initHeight)
	: PathFinding(initWidth,initHeight)
{
}

void Dijkstra::Init(vector<vector<bool>>* mapInfo, vector<vector<Node::NodeState>>* tileStateMapInfo, const Tile& startPosInfo, const Tile& targetPosInfo)
{
	PathFinding::Init(mapInfo, tileStateMapInfo, startPosInfo, targetPosInfo);

	//openList초기화
	//----------------------------------------------
	while (!searchNodeQueue.empty())
	{
		searchNodeQueue.pop();
	}

	double heuristic = ComputeEuclideanHeuristic(startTile.rowIdx,startTile.colIdx,targetTile.rowIdx,targetTile.colIdx);

	shared_ptr<Node> startNode = make_shared<Node>(Node::NodeState::start, startTile.rowIdx, startTile.colIdx);
	searchNodeQueue.push(make_pair(heuristic, startNode));
	//----------------------------------------------

	if (distanceVec.size() != 0)
	{
		for (int rowIdx = 0; rowIdx < height; ++rowIdx)
		{
			isInQueue[rowIdx].clear();
			distanceVec[rowIdx].clear();
		}
		isInQueue.clear();
		distanceVec.clear();
	}

	for (int rowIdx = 0; rowIdx < height; ++rowIdx)
	{
		vector<double> tempDist(width, 0x6FFFFFF);
		distanceVec.push_back(tempDist);

		vector<bool> tempBool(width, false);
		isInQueue.push_back(tempBool);
	}

	distanceVec[startTile.rowIdx][startTile.colIdx] = 0;
	isInQueue[startTile.rowIdx][startTile.colIdx] = true;

	map = mapInfo;
}

bool Dijkstra::FindStep()
{
	//탐색할 노드가 없는 경우 return;
	if (searchNodeQueue.empty())
	{
		canConnectPath = false;
		completePathFind = true;
		return true;
	}
	
	//현재 까지의 distance값이 가장 작은 노드를 꺼낸다.
	//---------------------------------------------------------------------
	pair<double,shared_ptr<Node>> curPair = searchNodeQueue.top();
	searchNodeQueue.pop();
	shared_ptr<Node> curNode = curPair.second;
	//---------------------------------------------------------------------

	//해당 노드가 도착 지점이면 경로 찾기 완료
	//---------------------------------------------------------------------
	if (curNode->rowIdx == targetTile.rowIdx && curNode->colIdx == targetTile.colIdx)
	{
		canConnectPath = true;
		completePathFind = true;
		
		if (!speedTestOn)
			RemoveCornerCollisionPath();

		return true;
	}
	//---------------------------------------------------------------------

	double startToCurNodeDist = curPair.first;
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
				path[moveResulRowIdx][moveResultColIdx] = Tile(curNodeRowIdx, curNodeColIdx);
			}

			//이번 타일이 openList에 없는 경우 Node를 생성해서 openList에 저장
			if (!isInQueue[moveResulRowIdx][moveResultColIdx])
			{
				isInQueue[moveResulRowIdx][moveResultColIdx] = true;

				shared_ptr<Node> newNode = make_shared<Node>(Node::NodeState::readytovisited, moveResulRowIdx, moveResultColIdx);
				searchNodeQueue.push(make_pair(newDist, newNode));

				if ((*tileStateMap)[moveResulRowIdx][moveResultColIdx] == Node::NodeState::possible)
					(*tileStateMap)[moveResulRowIdx][moveResultColIdx] = Node::NodeState::readytovisited;
			}
		}
	}

	if ((*tileStateMap)[curNodeRowIdx][curNodeColIdx] == Node::NodeState::readytovisited)
		(*tileStateMap)[curNodeRowIdx][curNodeColIdx] = Node::NodeState::visited;

	return false;
}
