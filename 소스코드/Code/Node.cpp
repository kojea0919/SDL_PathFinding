#include "Node.h"

Node::Node(NodeState NodeState, int row, int col)
	: rowIdx(row), colIdx(col), curState(NodeState)
{
}