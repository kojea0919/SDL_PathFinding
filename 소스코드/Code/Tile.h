#pragma once

struct Tile
{
	int rowIdx = -1;
	int colIdx = -1;

	Tile(int row, int col)
		: rowIdx(row), colIdx(col)
	{
	}
	Tile()
	{
	}

	Tile operator+(const Tile& otherTile)
	{
		return Tile(rowIdx + otherTile.rowIdx, colIdx + otherTile.colIdx);
	}
};