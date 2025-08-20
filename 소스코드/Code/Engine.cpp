#include "Engine.h"
#include <string>
#include <iostream>
#include "Dijkstra.h"
#include "AStar.h"
#include "JPS.h"
#include "Player.h"
#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_sdlrenderer2.h"

using namespace std;

Engine::Engine()
	: window(nullptr), renderer(nullptr), event(SDL_Event()), nodeDrawMode(Node::NodeState::start),
	curMode(PathFindingMode::Dijkstra), isFindStart(false), playerMoveStart(false),
	newY(0), newX(0), mouseY(0), mouseX(0), ImpossibleNum()
{
	dij = make_shared<Dijkstra>(winWidth / squareSize, winHeight / squareSize);
	astar = make_shared<AStar>(winWidth / squareSize, winHeight / squareSize);
	jps = make_shared<Jps>(winWidth / squareSize, winHeight / squareSize);
	
	testDij = make_shared<Dijkstra>(testWidth / testSquareSize, testHeight / testSquareSize);
	testDij->SetSpeedTestOn();
	testAstar = make_shared<AStar>(testWidth / testSquareSize, testHeight / testSquareSize);
	testAstar->SetSpeedTestOn();
	testJps = make_shared<Jps>(testWidth / testSquareSize, testHeight / testSquareSize);
	testJps->SetSpeedTestOn();

	curPathFinding = dij;	

	offsetX = squareSize / 2;
	offsetY = squareSize / 2;

	srand((unsigned int)time(NULL));

	colorMapping[Node::NodeState::possible] = color::GetPossibleColor();
	colorMapping[Node::NodeState::impossible] = color::GetImpossibleColor();
	colorMapping[Node::NodeState::start] = color::GetStartColor();
	colorMapping[Node::NodeState::target] = color::GetTargetColor();
	colorMapping[Node::NodeState::visited] = color::GetVisitedColor();
	colorMapping[Node::NodeState::readytovisited] = color::GetReadyToVisitedColor();

}

Engine::~Engine()
{	
	ImGui_ImplSDLRenderer2_Shutdown();
	ImGui_ImplSDL2_Shutdown();
	ImGui::DestroyContext();
	
	if (renderer) {
		SDL_DestroyRenderer(renderer);
		renderer = nullptr;
	}

	if (window) {
		SDL_DestroyWindow(window);
		window = nullptr;
	}
}

void Engine::OperateEngine()
{
	SDL_Event event = GetEvent();

	if (Load())
	{
		while (true)
		{
			//SDL_PollEvent 
			//이벤트 큐에 이벤트가 있을 때마다 SDL_Event 구조체를 채우고
			//1을 반환하며, 이벤트가 없으면 0을 반환합니다.
			while (SDL_PollEvent(&event))
			{
				ImGui_ImplSDL2_ProcessEvent(&event);
				switch (event.type)
				{
					//종료 버튼
				case SDL_QUIT:
					return;
					//마우스 이동
				case SDL_MOUSEMOTION:
					updateMousePosition();
					break;
				case SDL_MOUSEBUTTONDOWN:
					handleMouse(true);
					break;
				case SDL_MOUSEBUTTONUP:
					handleMouse(false);
					break;
				case SDL_KEYDOWN:
					switch (event.key.keysym.scancode) {
					case SDL_SCANCODE_C:
						Reset();
						break;
					case SDL_SCANCODE_R:
						ClearPath();
						break;
					case SDL_SCANCODE_S://s버튼은 Start Node Setting
						SetNodeDrawMode(Node::NodeState::start);
						break;
					case SDL_SCANCODE_T://t버튼은 Target Node Setting
						SetNodeDrawMode(Node::NodeState::target);
						break;
					case SDL_SCANCODE_P://p버튼은 Possible Node Setting
						SetNodeDrawMode(Node::NodeState::possible);
						break;
					case SDL_SCANCODE_I://i버튼은 Impossible Node Setting
						SetNodeDrawMode(Node::NodeState::impossible);
						break;
					case SDL_SCANCODE_Z://z버튼은 pathfinding 시작
						//현재 속도 테스트 중이면 Start무시
						if(!isSpeedTesting)
							StartPathFinding();
						break;
					case SDL_SCANCODE_1:
						SetPathFindingMode(Engine::PathFindingMode::Dijkstra);
						break;
					case SDL_SCANCODE_2:
						SetPathFindingMode(Engine::PathFindingMode::AStar);
						break;
					case SDL_SCANCODE_3:
						SetPathFindingMode(Engine::PathFindingMode::Jps);
						break;
					case SDL_SCANCODE_4:
						curPathFinding->ChangeRemoveCollisionState();
						break;
					case SDL_SCANCODE_RIGHT:
						//현재 속도 테스트 중이면 무시
						if (!isSpeedTesting)
							StartNextStepPathFinding();
						break;
					}
					break;
				}
			}

			ClearWindow();

			//마우스 입력 처리 함수
			//현재 Path를 찾는 중이 아니고 마우스가 범위 내에 있다면 Click처리
			//-----------------------------------------------------------------
			if (!isFindStart && IsMouseInWindow())
				handleMouseClick();
			//-----------------------------------------------------------------

			UpdateGrid();
			
			if (isSpeedTesting)
			{
				CreateRandomNodeState();
			}

			//경로 찾기가 완료되고 연결 가능한 경로가 존재한다면 경로 그리기
			//-----------------------------------------------------------------
			else if (IsCompletePathFinding() && IsCanConnectPath())
				RenderPathLine();
			//-----------------------------------------------------------------

			if (playerMoveStart)
			{
				Player::GetPlayer().UpdatePos();
				Player::GetPlayer().Render();
			}

			RenderImGUI();
			

			UpdateRenderer();
		}
	}
}

int Engine::Load()
{
	if (SDL_Init(SDL_INIT_VIDEO) == -1) 
	{
		cout << SDL_GetError() << endl;
		return -1;		
	}

	//window setting
	//-------------------------------------------
	window = SDL_CreateWindow("PathFind", SDL_WINDOWPOS_UNDEFINED, SDL_WINDOWPOS_UNDEFINED, winWidth + uiWidth, winHeight, SDL_WINDOW_SHOWN);

	if (nullptr == window)
	{
		cout << SDL_GetError() << endl;
		return -1;
	}
	//-------------------------------------------

	//render setting
	//-------------------------------------------
	renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);

	if (nullptr == renderer)
	{
		cout << SDL_GetError() << endl;
		SDL_DestroyWindow(window);
		return -1;
	}
	//-------------------------------------------


	//ImGui Init
	//-------------------------------------------
	IMGUI_CHECKVERSION();
	ImGui::CreateContext();
	ImGuiIO& io = ImGui::GetIO(); (void)io;

	ImGui::StyleColorsDark();

	ImGui_ImplSDL2_InitForSDLRenderer(window, renderer);
	ImGui_ImplSDLRenderer2_Init(renderer);
	//-------------------------------------------

	//map Init
	//-------------------------------------------
	int width = winWidth / squareSize;
	for (int y = 0; y < winHeight; y += squareSize)
	{
		vector<bool> mapTemp(width, true);
		tileMap.push_back(mapTemp);

		vector<Node::NodeState> tileStateTemp(width, Node::NodeState::possible);
		tileStateMap.push_back(tileStateTemp);
	}
	//-------------------------------------------

	//test map Init
	//-------------------------------------------
	width = testWidth / testSquareSize;
	for (int y = 0; y < testHeight; y += testSquareSize)
	{
		vector<bool> mapTemp(width, true);
		testMap.push_back(mapTemp);

		vector<Node::NodeState> nodeStateTemp(width, Node::NodeState::possible);
		testNodeStateMap.push_back(nodeStateTemp);
	}
	//-------------------------------------------

	Player::GetPlayer().Init();

	return 1;
}

void Engine::ClearWindow()
{
	SDL_SetRenderDrawColor(this->renderer, 0xFF, 0xFF, 0xFF, 0xFF);
	SDL_RenderClear(this->renderer);
}

void Engine::DrawGrid()
{
	int height = winHeight / squareSize;
	int width = winWidth / squareSize;
	for (int rowIdx = 0; rowIdx < height; ++rowIdx)
	{
		for (int colIdx = 0; colIdx < width; ++colIdx)
		{	
			DrawTile(tileStateMap[rowIdx][colIdx], colIdx, rowIdx);
		}
	}
}

void Engine::UpdateRenderer()
{
	SDL_RenderPresent(renderer);
}

void Engine::StartPathFinding()
{
	if (startTile.colIdx == -1 || targetTile.colIdx == -1)
	{
		return;
	}

	//pathfind를 아직 시작 안한 경우에만 init
	if (nullptr != curPathFinding && !isFindStart)
	{
		curPathFinding->Init(&tileMap, &tileStateMap, startTile, targetTile);
	}

	isFindStart = true;
}

	

void Engine::StartNextStepPathFinding()
{
	if (curPathFinding->IsComplete())
		return;

	if (isFindStart)
		curPathFinding->FindStep();

}

bool Engine::IsCompletePathFinding() const
{
	if (curPathFinding)
		return curPathFinding->IsComplete();
	return false;
}

bool Engine::IsCanConnectPath() const
{
	if (curPathFinding)
		return curPathFinding->IsCanConnect();
	return false;
}

void Engine::DrawTile(Node::NodeState state, int x, int y)
{
	color curColor = colorMapping[state];

	SDL_SetRenderDrawColor(renderer, curColor.GetRed(), curColor.GetGreen(), curColor.GetBlue(), curColor.GetAlpha());

	SDL_Rect rect;
	rect.x = x* squareSize;
	rect.y = y* squareSize;
	rect.w = squareSize;
	rect.h = squareSize;

	//사각형 내부 색, 위치, 크기 setting
	SDL_RenderFillRect(renderer, &rect);

	int rowIdx = newY / squareSize;
	int colIdx = newX / squareSize;
	
	if (rowIdx == y && colIdx == x)
	{
		SDL_SetRenderDrawColor(renderer, 255, 255,255, 255);
	}
	else
		SDL_SetRenderDrawColor(renderer, 0x00, 0x00, 0x00, 0x00);

	SDL_RenderDrawRect(renderer, &rect);
	
}

void Engine::UpdateGrid()
{
	if (!loaded)
		Reset();

	DrawGrid();
}

void Engine::RenderImGUI()
{
	ImGui_ImplSDLRenderer2_NewFrame();
	ImGui_ImplSDL2_NewFrame();
	ImGui::NewFrame();
	ImGui::SetNextWindowPos(ImVec2((float)winWidth, 0));
	ImGui::SetNextWindowSize(ImVec2((float)uiWidth, (float)uiHeight));
	ImGui::Begin("PathFinding");

	ImGui::SetWindowFontScale(1.2f);
	ImGui::Text("Select Tile Draw Mode");
	ImGui::SetWindowFontScale(1.0f);

	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 5);

	//현재 Node 그리기 모드에 해당하는 Text는 색을 칠해서 출력
	//-------------------------------------------------------------------------
	//-------------------------------------------------------------------------
	if (nodeDrawMode == Node::NodeState::start)
		ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f ,1.0f),"Start Tile Setting Key : S");
	else
		ImGui::Text("Start Tile Setting Key : S");

	if (nodeDrawMode == Node::NodeState::target)
		ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "Target Tile Setting Key : T");
	else
		ImGui::Text("Target Tile Setting Key : T");

	if (nodeDrawMode == Node::NodeState::impossible)
		ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "Impossible Tile Setting Key : I");
	else
		ImGui::Text("Impossible Tile Setting Key : I");

	if (nodeDrawMode == Node::NodeState::possible)
		ImGui::TextColored(ImVec4(1.0f, 0.0f, 1.0f, 1.0f), "Possible Tile Setting Key : P");
	else
		ImGui::Text("Possible Tile Setting Key : P");
	ImGui::Text("========================================");
	//-------------------------------------------------------------------------
	//-------------------------------------------------------------------------


	//현재 선택된 알고리즘에 해당하는 Text는 색을 칠해서 출력
	//-------------------------------------------------------------------------
	//-------------------------------------------------------------------------
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 10);
	
	ImGui::SetWindowFontScale(1.2f);
	ImGui::Text("Select PathFinding Algorithm");
	ImGui::SetWindowFontScale(1.0f);

	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 5);

	if (curMode == PathFindingMode::Dijkstra)
		ImGui::TextColored(ImVec4(0.0f, 1.0f, 1.0f, 1.0f), "Dijkstra Setting Key : 1");
	else
		ImGui::Text("Dijkstra Setting Key : 1");

	if (curMode == PathFindingMode::AStar)
		ImGui::TextColored(ImVec4(0.0f, 1.0f, 1.0f, 1.0f), "AStar Setting Key : 2");
	else
		ImGui::Text("AStar Setting Key : 2");

	if (curMode == PathFindingMode::Jps)
		ImGui::TextColored(ImVec4(0.0f, 1.0f, 1.0f, 1.0f), "Jps Setting Key : 3");
	else
		ImGui::Text("Jps Setting Key : 3");

	ImGui::Text("Collision Remove On Off Key : 4");
	string switchStr;
	if (curPathFinding->GetIsRemoveCollision())
		switchStr = "On";
	else
		switchStr = "\t\tOff";

	ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), switchStr.c_str());

	ImGui::Text("========================================");
	//-------------------------------------------------------------------------
	//-------------------------------------------------------------------------


	//Find Path Key와 Step Key출력
	//-------------------------------------------------------------------------
	//-------------------------------------------------------------------------
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 10);

	if(curPathFinding && isFindStart)
		ImGui::TextColored(ImVec4(1.0f, 0.0f, 1.0f, 1.0f),"Find Path Key : Z");
	else
		ImGui::Text("Find Path Key : Z");

	ImGui::Text("Next Step Key : ->");
	ImGui::Text("Path Clear : R");
	ImGui::Text("Clear : C");
	ImGui::Text("========================================");
	//-------------------------------------------------------------------------
	//-------------------------------------------------------------------------

	//결과 출력
	//-------------------------------------------------------------------------
	string result = "Result : ";
	if (curPathFinding && curPathFinding->IsComplete() && curPathFinding->IsCanConnect())
		result += "Success";
	else if (curPathFinding && curPathFinding->IsComplete() && !curPathFinding->IsCanConnect())
		result += "Fail";
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 10);
	ImGui::SetWindowFontScale(1.2f);
	ImGui::Text(result.c_str());
	ImGui::SetWindowFontScale(1.0f);
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 3);
	if (ImGui::Button("Move"))
	{
		if (curPathFinding->IsComplete() && curPathFinding->IsCanConnect())
		{
			playerMoveStart = true;
			curPathFinding->CopyPathToPlayer();
			Player::GetPlayer().SetStartTile(startTile);
		}
	}
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 10);
	ImGui::Text("========================================");
	//-------------------------------------------------------------------------


	//PathFinding알고리즘 속도 테스트
	//-------------------------------------------------------------------------
	ImGui::SetWindowFontScale(1.2f);
	ImGui::Text("Speed Test");
	ImGui::SetWindowFontScale(1.0f);
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 5);

	ImGui::PushItemWidth(50);
	string curImpossibleNumStr = "Impossible Num(0 ~ ";
	string maxNumStr = to_string(testWidth / testSquareSize * testHeight / testSquareSize - 2);
	curImpossibleNumStr += maxNumStr + ")";
	ImGui::InputText(curImpossibleNumStr.c_str(), ImpossibleNumBuf, sizeof(ImpossibleNumBuf));
	ImGui::PopItemWidth();

	ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.5f, 0.5f, 1.0f));
	ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.3f, 0.3f, 0.3f, 1.0f));
	ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.6f, 0.6f, 0.6f, 1.0f));
	
	if (ImGui::Button("Start") && strlen(ImpossibleNumBuf) != 0) {
		ImpossibleNum = min(stoi(ImpossibleNumBuf),stoi(maxNumStr.c_str()));
		isSpeedTesting = true;
	}

	ImGui::SameLine();
	if (ImGui::Button("Stop")) {
		isSpeedTesting = false;
		testNum = 0;
		dijAcc = 0;
		astarAcc = 0;
		jpsAcc = 0;
	}

	ImGui::PopStyleColor(3);

	ImGui::SameLine();
	ImGui::Text("    Current Test Case :");
	ImGui::SameLine();
	ImGui::Text(to_string(testNum).c_str());

	if (isSpeedTesting)
	{
		ImGui::SetWindowFontScale(1.2f);
		string speedPrintStr = "Dijkstra : ";
		speedPrintStr += (to_string(dijAcc / max(1,testNum)) + " ms");
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 3);
		ImGui::Text(speedPrintStr.c_str());
		
		speedPrintStr = "AStar : ";
		speedPrintStr += (to_string(astarAcc / max(1, testNum)) + " ms");
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 3);
		ImGui::Text(speedPrintStr.c_str());

		speedPrintStr = "JPS : ";
		speedPrintStr += (to_string(jpsAcc / max(1, testNum)) + " ms");
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 3);
		ImGui::Text(speedPrintStr.c_str());
		ImGui::SetWindowFontScale(1.0f);
	}
	

	//-------------------------------------------------------------------------

	ImGui::End();
	ImGui::Render();

	ImGui_ImplSDLRenderer2_RenderDrawData(ImGui::GetDrawData(), renderer);
}

void Engine::RenderPathLine()
{
	if (curPathFinding)
		curPathFinding->Render(renderer);
}

void Engine::updateMousePosition()
{
	if (!loaded)
		return;

	int xPos, yPos;
	SDL_GetGlobalMouseState(&mouseX, &mouseY); // Updates mouseX and mouseY variables with the mouse position within the display.	
	SDL_GetWindowPosition(window, &xPos, &yPos); // Updates xPos and yPos variables with the window position within the display.

	if (mouseX < xPos || mouseX > xPos + winWidth + uiWidth || mouseY > yPos + winHeight || mouseY < yPos)
		return;

	newX = mouseX - xPos - 1;
	newY = mouseY - yPos - 1;

}

void Engine::handleMouseClick()
{
	if (!loaded)
		return;

	int row = newY / squareSize;
	int column = newX / squareSize;

	//마우스가 클릭된 경우
	if (mouseDown)
	{
		//현재 그리기 모드에 따라서 현재 map의 상태를 Setting
		//----------------------------------------------------
		switch (nodeDrawMode)
		{
		case Node::NodeState::possible:
			tileMap[row][column] = true;
			break;
		case Node::NodeState::impossible:
			tileMap[row][column] = false;
			break;
		case Node::NodeState::start:
			if(startTile.rowIdx != -1)
				tileStateMap[startTile.rowIdx][startTile.colIdx] = Node::NodeState::possible;
			startTile.rowIdx = row;
			startTile.colIdx = column;
			break;
		case Node::NodeState::target:
			if(targetTile.rowIdx != -1)
				tileStateMap[targetTile.rowIdx][targetTile.colIdx] = Node::NodeState::possible;
			targetTile.rowIdx = row;
			targetTile.colIdx = column;
			break;
		default:
			break;
		}

		tileStateMap[row][column] = nodeDrawMode;
		//----------------------------------------------------
	}
}

void Engine::Reset() 
{
	loaded = true;

	ResetGrid();

	curPathFinding->Reset();
	isFindStart = false;
	playerMoveStart = false;

	startTile.rowIdx = -1;
	startTile.colIdx = -1;
	targetTile.rowIdx = -1;
	targetTile.colIdx = -1;
}

void Engine::ClearPath()
{
	curPathFinding->ClearPath();

	int height = winHeight / squareSize;
	int width = winWidth / squareSize;
	for (int rowIdx = 0; rowIdx < height; ++rowIdx)
	{
		for (int colIdx = 0; colIdx < width; ++colIdx)
		{
			Node::NodeState curState = tileStateMap[rowIdx][colIdx];
			if (curState == Node::NodeState::readytovisited ||
				curState == Node::NodeState::visited)
				tileStateMap[rowIdx][colIdx] = Node::NodeState::possible;
		}
	}

	isFindStart = false;
	playerMoveStart = false;
}

void Engine::SetPathFindingMode(PathFindingMode newMode)
{
	//현재 길찾기가 가동중이면 바꾸지 않고 return
	//--------------------------------------------
	if (curPathFinding && isFindStart)
		return;
	//--------------------------------------------

	curMode = newMode;
	switch (newMode)
	{
	case PathFindingMode::Dijkstra:
		curPathFinding = dij;
		break;
	case PathFindingMode::AStar:
		curPathFinding = astar;
		break;
	case PathFindingMode::Jps:
		curPathFinding = jps;
		break;
	default:
		curPathFinding = nullptr;
		break;
	}
}

void Engine::ResetGrid()
{
	int height = winHeight / squareSize;
	int width = winWidth / squareSize;
	for (int rowIdx = 0; rowIdx < height; ++rowIdx)
	{
		for (int colIdx = 0; colIdx < width; ++colIdx)
		{
			tileStateMap[rowIdx][colIdx] = Node::NodeState::possible;
			tileMap[rowIdx][colIdx] = true;
		}
	}

	isFindStart = false;
}

bool Engine::IsMouseInWindow()
{
	//마우스가 창을 나간 경우
	if (newX < 0 || newX >= winWidth || newY < 0 || newY >= winHeight)
		return false;

	return true;
}

void Engine::CreateRandomNodeState()
{
	int width = testWidth / testSquareSize;
	int height = testHeight / testSquareSize;
	for (int colIdx = 0; colIdx < height; ++colIdx)
	{
		for (int rowIdx = 0; rowIdx < width; ++rowIdx)
		{
			testMap[rowIdx][colIdx] = true;
			testNodeStateMap[rowIdx][colIdx] = Node::NodeState::possible;
		}
	}

	int totalNodeNum = testWidth / testSquareSize * testHeight / testSquareSize;

	int randRowIdx;
	int randColIdx;

	//입력 받은 숫자만큼 map에 장애물 생성
	//------------------------------------------------
	for (int i = 0; i < ImpossibleNum; ++i)
	{
		randRowIdx = rand() % height;
		randColIdx = rand() % width;
		testMap[randRowIdx][randColIdx] = false;
		testNodeStateMap[randRowIdx][randColIdx] = Node::NodeState::impossible;
	}
	//------------------------------------------------

	//랜덤 위치에 Start, Target노드 생성
	//------------------------------------------------
	int randStartRowIdx = rand() % height;
	int randStartColIdx = rand() % width;
	testStartTile = Tile(randStartRowIdx, randStartColIdx);

	testNodeStateMap[randStartRowIdx][randStartColIdx] = Node::NodeState::start;

	int randTargetRowIdx;
	int randTargetColIdx;
	do
	{
		randTargetRowIdx = rand() % height;
		randTargetColIdx = rand() % width;
	} while (randTargetRowIdx == randStartRowIdx && randTargetColIdx == randStartColIdx);
	testTargetTile = Tile(randTargetRowIdx, randTargetColIdx);

	testNodeStateMap[randTargetRowIdx][randTargetColIdx] = Node::NodeState::target;

	//------------------------------------------------

	testDij->Init(&testMap, &testNodeStateMap, testStartTile, testTargetTile);
	testAstar->Init(&testMap, &testNodeStateMap, testStartTile, testTargetTile);
	testJps->Init(&testMap, &testNodeStateMap, testStartTile , testTargetTile);

	++testNum;
	
	auto before = chrono::system_clock::now();
	while (!testDij->FindStep()) { }
	auto after = chrono::system_clock::now();
	dijAcc += std::chrono::duration_cast<std::chrono::milliseconds>(after - before).count();

	before = chrono::system_clock::now();
	while (!testAstar->FindStep()) { }
	after = chrono::system_clock::now();
	astarAcc += std::chrono::duration_cast<std::chrono::milliseconds>(after - before).count();

	before = chrono::system_clock::now();
	while (!testJps->FindStep()) { }
	after = chrono::system_clock::now();
	jpsAcc += std::chrono::duration_cast<std::chrono::milliseconds>(after - before).count();
}

bool Engine::PlayerCollisionCheck(int xPos, int yPos)
{
	int colIdx = xPos / squareSize;
	int rowIdx = yPos / squareSize;

	int height = winHeight / squareSize;
	int width = winWidth / squareSize;

	for (size_t idx = 0; idx < 8; ++idx)
	{
		int targetColIdx = colIdx + dir[idx].colIdx;
		int targetRowIdx = rowIdx + dir[idx].rowIdx;

		if (targetColIdx == -1 || targetRowIdx == -1 || targetColIdx >= width || targetRowIdx >= height) //*****
			continue;

		if (tileMap[targetRowIdx][targetColIdx])
			continue;

		int tileCenterXPos = targetColIdx * squareSize + offsetX;
		int tileCenterYPos = targetRowIdx * squareSize + offsetY;

		double dist = sqrt(pow(xPos - tileCenterXPos, 2) + pow(yPos - tileCenterYPos, 2));

		int playerSize = Player::GetPlayer().GetPlayerSize();

		if (dist < squareSize)
			return false;

	}

	return true;
}