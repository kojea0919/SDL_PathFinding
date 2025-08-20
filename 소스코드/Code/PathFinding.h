#pragma once

#include <queue>
#include <vector>
#include <stack>
#include <memory>
#include "Node.h"
#include "Tile.h"

using namespace std;

enum Dir
{
	BOTTOM = 0,
	TOP,
	RIGHT,
	LEFT,
	RIGHTBOTTOM,
	LEFTBOTTOM,
	RIGHTTOP,
	LEFTTOP
};

class PathFinding
{
public:
	PathFinding(int initWidth, int initHeight);
	virtual ~PathFinding() = 0;

public:
	virtual void Init(vector<vector<bool>>* mapInfo, vector<vector<Node::NodeState>>* tileStateMapInfo,
		const Tile& startTileInfo, const Tile& targetTileInfo);

	void Render(SDL_Renderer* renderer);

	//FindStep함수
	//--------------------------------------------------------------
	//길찾기 1단계씩 진행하는 함수
	//탐색해야할 노드가 남은 경우 false 탐색 완료한 경우 true를 반환
	virtual bool FindStep() = 0;
	//--------------------------------------------------------------


public:
	bool IsComplete() const { return completePathFind; }
	bool IsCanConnect() const { return canConnectPath; }
	void Reset() { completePathFind = false; }
	void ClearPath();
	bool GetIsRemoveCollision() const { return collisionRemove; }
	void ChangeRemoveCollisionState() { collisionRemove = !collisionRemove; }
	void SetSpeedTestOn() { speedTestOn = true; }

	void CopyPathToPlayer();

protected:
	double ComputeEuclideanHeuristic(int row1,int col1,int row2, int col2)
	{
		return sqrt(pow((row1 - row2), 2) +
			pow(col1 - col2, 2));
	}

	bool BoundaryCheck(int rowIdx, int colIdx);
	bool BoundaryAndImpossibleCheck(int rowIdx, int colIdx);
	bool ConnectCheck(int curRowIdx, int curColIdx, int moveRowIdx, int moveColIdx);

	void RemoveCornerCollisionPath();

protected:
	vector<vector<Tile>>* renderPath;					//렌더용 경로
	vector<vector<Tile>> path;							//결과 경로(Target -> Start 순으로 저장)
	vector<vector<Tile>> collisionRemovePath;			//충돌 제거용 경로  (1에서 5로 갈 때 1 4 5순으로 돌아가는 경로)
														//ex 1 X 3
														//   4 5 6
														//	 7 8 9

	vector<vector<bool>>* map;							//현재 맵 
	vector<vector<Node::NodeState>>* tileStateMap;		//현재 타일들의 상태

	Tile startTile;										//시작 지점 tile
	Tile targetTile;									//도착 지점 tile

	bool completePathFind = false;						//경로 찾기를 완료했는지 나타내는 변수
	bool canConnectPath = false;						//완료된 알고리즘이 경로를 찾았는지 나타내는 변수
										 
	const int width;											//Tile의 가로 개수
	const int height;											//Tile의 세로 개수

	//현재 타일 좌표로 부터 8방향으로 이동하기 위핸 2차원 배열
	const Tile dir[8] = { {1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1} };

	//searchDir 방향으로 이동시 필요한 Weight값 배열
	const double dirWeight[8] = { 1,1,1,1,1.4,1.4,1.4,1.4 };
	
	bool collisionRemove = false;

	bool speedTestOn;
};