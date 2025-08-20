#pragma once

#include <chrono>
#include <SDL.h>
#include <map>
#include <vector>
#include <limits>
#include "Node.h"
#include "JPS.h"
#include "AStar.h"
#include "Dijkstra.h"

using namespace std;

struct color
{
public:
	static color GetPossibleColor() { return color(0xFF, 0xFF, 0xFF, 0xFF); }
	static color GetImpossibleColor() { return color(0x49, 0x50, 0x57, 0xFF); }
	static color GetStartColor() { return color(0x00, 0x00, 0xFF, 0xFF); }
	static color GetTargetColor() { return color(0xFF, 0x00, 0x00, 0xFF); }
	static color GetVisitedColor() { return color(175, 238, 238, 0xFF); }
	static color GetReadyToVisitedColor() { return color(152, 251, 152, 0xFF); }

public:
	Uint8 GetRed() const { return r; }
	Uint8 GetGreen() const { return g; }
	Uint8 GetBlue() const { return b; }
	Uint8 GetAlpha() const { return a; }

public:
	color(Uint8 red, Uint8 green, Uint8 blue, Uint8 alpha)
		: r(red), g(green), b(blue), a(alpha)
	{
	}
	color()
		:r(0), g(0), b(0), a(0)
	{
	}

private:
	Uint8 r;
	Uint8 g;
	Uint8 b;
	Uint8 a;
};

class Engine
{
public:
	enum class PathFindingMode
	{
		Dijkstra,
		AStar,
		Jps
	};
	

public:
	static Engine& GetEngine()
	{
		static Engine e;
		return e;
	}
	void OperateEngine();		//엔진 작동 시작

	int GetOffsetX() const { return offsetX; }
	int GetOffsetY() const { return offsetY; }

	int GetTileWidth() const { return squareSize; }
	int GetTileHeight() const { return squareSize; }

	SDL_Renderer* GetRenderer() { return renderer; }

	bool PlayerCollisionCheck(int xPos, int yPos);

private:
	Engine();
	~Engine();

private:
	int Load();
	
	//window 흰색으로 다시 render
	void ClearWindow();
	void DrawGrid();
	void UpdateRenderer();
	void UpdateGrid();

	void RenderImGUI();

	void RenderPathLine();


	//마우스 관련 함수
	//--------------------------------------------------------------
	void updateMousePosition();	//마우스 위치 Update함수
	void handleMouse(bool buttonDown) { mouseDown = buttonDown; }

	void handleMouseClick();	//마우스 입력 처리 함수
	//--------------------------------------------------------------


	SDL_Event GetEvent() { return event; }

	void SetNodeDrawMode(Node::NodeState state) { nodeDrawMode = state; }

	void StartPathFinding();
	void StartNextStepPathFinding();

	bool IsCompletePathFinding() const;		//길찾기 알고리즘의 실행이 끝났으면 true를 반환
	bool IsCanConnectPath() const;			//길찾기 알고리즘이 경로를 찾았으면 true를 반환

	void Reset();
	void ClearPath();

	void SetPathFindingMode(PathFindingMode newMode);

	void DrawTile(Node::NodeState state, int x, int y);

	void ResetGrid();
	
	bool IsMouseInWindow();

	void CreateRandomNodeState();//속도 테스트용 랜덤맵 생성

private:
	//----------------------------------------------
	//SDL_CreateWindow 함수 호출을 통해 얻어낸다.
	SDL_Window* window;
	
	// 그래픽을 그리는 데 필요한 모든 기능을 제공
	SDL_Renderer* renderer;
	SDL_Event event;
	//----------------------------------------------

	//사용자가 Setting한 맵을 길찾기 알고리즘에 필요한 정보로
	//변환하여 저장할 vector
	//----------------------------------------------
	vector<vector<bool>> tileMap;						//장애물 표시용 map
	vector<vector<Node::NodeState>> tileStateMap;		//tile상태 render용 map

	Tile startTile;							//시작 노드 위치
	Tile targetTile;						//도착 노드 위치
	//----------------------------------------------


	//길찾기 알고리즘
	//-----------------------------------
	shared_ptr<Dijkstra> dij;
	shared_ptr<AStar> astar;
	shared_ptr<Jps> jps;
	shared_ptr<PathFinding> curPathFinding;

	shared_ptr<Dijkstra> testDij;
	shared_ptr<AStar> testAstar;
	shared_ptr<Jps> testJps;
	//-----------------------------------

	Node::NodeState nodeDrawMode;	//현재 그리기 모드

	map<Node::NodeState, color> colorMapping;

	bool loaded = false;
	bool mouseDown = false;

	//창 크기 변수
	//-----------------------
	int winWidth = 900;
	int winHeight = 600;
	//-----------------------

	//ImGUI창 크기 변수
	//-----------------------
	int uiWidth = 300;
	int uiHeight = 600;
	//-----------------------

	//사각형 크기
	const int squareSize = 30;

	//마우스 현재 위치
	//-----------------------
	int mouseX;
	int mouseY;
	//-----------------------

	int newX;
	int newY;

	int offsetX;
	int offsetY;

	PathFindingMode curMode;

	bool isFindStart;

	bool playerMoveStart;

	//Speed Test관련 변수
	//--------------------------------
	bool isSpeedTesting = false;

	char ImpossibleNumBuf[8] = {};
	int ImpossibleNum;				//사용자가 설정한 장애물 개수

	vector<vector<bool>> testMap;
	vector<vector<Node::NodeState>> testNodeStateMap;

	Tile testStartTile;				//시작 노드 위치
	Tile testTargetTile;			//도착 노드 위치

	const int testWidth = 4000;
	const int testHeight = 4000;
	const int testSquareSize = 20;

	long long dijAcc = 0;
	long long astarAcc = 0;
	long long jpsAcc = 0;

	int testNum = 0;				//테스트 시행 횟수
	//--------------------------------

	//현재 타일 좌표로 부터 8방향으로 이동하기 위핸 2차원 배열
	const Tile dir[8] = { {1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1} };
};