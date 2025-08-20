#pragma once

#include "SDL.h"

using namespace std;

struct Node
{
	//노드 현재 상태
	enum NodeState
	{
		possible,			//비어있는 상태
		impossible,			//벽
		start,				//시작 노드
		target,				//도착 노드
		visited,			//방문한 노드
		readytovisited,		//큐에 들어있는 노드
	};

	Node(NodeState NodeState, int row, int col);
	~Node() { }

	int rowIdx;
	int colIdx;

	NodeState curState;
};