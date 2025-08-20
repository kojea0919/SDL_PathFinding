#pragma once

#include <queue>
#include "Node.h"
#include "PathFinding.h"

class Jps : public PathFinding
{
public:
	Jps(int initWidth,int initHeight);
	~Jps() {};
	
public:
	virtual void Init(vector<vector<bool>>* mapInfo, vector<vector<Node::NodeState>>* nodeStateMapInfo,
		const Tile& startPosInfo, const Tile& targetPosInfo) override;

	bool FindStep();

private:
	void InsertOpenList(int rowIdx, int colIdx);

	//SearchTiles함수
	//-----------------------------------------------------------------------------------------------------------
	//수직이나 수평방향의 Jump가 가능한 Tile을 판별해서 반환
	//curRowIdx, curColIdx : 탐색을 시작할 Tile의 가로 세로 인덱스
	//curDir : curDir방향으로 이동하면서 Jump가 가능한 TIle을 판별(Top,Bottom,Left,Right만 가능)
	Tile SearchTiles(int curRowIdx, int curColIdx, Dir curDir);
	//-----------------------------------------------------------------------------------------------------------

	//SearchTilesDiagonal함수
	//-----------------------------------------------------------------------------------------------------------
	//대각선 방향의 Jump가 가능한 Tile을 판별해서 반환
	//curRowIdx, curColIdx : 탐색을 시작할 Tile의 가로 세로 인덱스
	//curDir : curDir방향으로 이동하면서 Jump가 가능한 TIle을 판별(RihgTop,RightBottom,LeftTop,leftBottom만 가능)
	//curRowDir, curColDir : curDir의 가로 세로 이동 방향
	Tile SearchTilesDiagonal(int curRowIdx, int curColIdx, Dir curDir, Dir curRowDir, Dir curColDir);
	//-----------------------------------------------------------------------------------------------------------

	//Jump함수
	//해당 방향으로 SearchTile함수를 호출해서 받은 Tile을 OpenList에 넣어주고
	//새로운 Tile의 path를 현재 Tile로 설정해준다.
	//-----------------------------------------------------------------------------------------------------------
	void JumpWidthHeight(int curRowIdx, int curColIdx, Dir curDir);
	void JumpDiagonal(int curRowIdx, int curColIdx, Dir curDir, Dir rowDir, Dir colDir);
	//-----------------------------------------------------------------------------------------------------------

private:
	vector<vector<bool>> isInOpenList;
	vector<vector<double>> distanceVec;			//시작 노드에서 해당 노드까지의 거리

	priority_queue<pair<double, shared_ptr<Node>>, vector<pair<double, shared_ptr<Node>>>, greater<pair<double, shared_ptr<Node>>>> openList;



	//-----------------------------------------------------------------------------------------------------------
	vector<vector<Dir>> searchDirInfoVec;		//해당 방향으로 이동시 탐색해야 하는 방향에 대한 정보를 저장한 vector
												//ex) searchDirInfo[RIGHT] = { TOP, RIGHTTOP, BOTTOM, RIGHTBOTTOM }
												// O X O
												// O * O
												// O X O  이렇게 위나 아래가 막혀있는 경우를 찾아야 하기 때문에 이 정보를 저장해둔다.
	//-----------------------------------------------------------------------------------------------------------
};