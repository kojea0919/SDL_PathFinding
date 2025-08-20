#pragma once

#include <queue>
#include <vector>
#include "Node.h"
#include "PathFinding.h"

class Dijkstra : public PathFinding
{
public:
	Dijkstra(int initWidth, int initHeight);
	~Dijkstra() {};

public:
	virtual void Init(vector<vector<bool>>* mapInfo, vector<vector<Node::NodeState>>* nodeStateMapInfo,
		const Tile& startPosInfo, const Tile& targetPosInfo) override;

	bool FindStep();

private:
	vector<vector<bool>> isInQueue;
	vector<vector<double>> distanceVec;//시작 노드에서 해당 노드까지의 거리

	priority_queue<pair<double, shared_ptr<Node>>, vector<pair<double, shared_ptr<Node>>>, greater<pair<double, shared_ptr<Node>>>> searchNodeQueue;//시작 노드부터 거리가 가장 가까운 순으로 정렬

};