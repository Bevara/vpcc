/*
 *  The nearest neighbours of a point: a k-d tree over whole coordinates.
 *
 *  The cuts and the order of the search are those of nanoflann, which MPEG's
 *  test model uses: among points at the same distance, the ones found are then
 *  the same.
 *
 *  Copyright 2008-2009  Marius Muja (mariusm@cs.ubc.ca). All rights reserved.
 *  Copyright 2008-2009  David G. Lowe (lowe@cs.ubc.ca). All rights reserved.
 *  Copyright 2011-2016  Jose Luis Blanco (joseluisblancoc@gmail.com).
 *    All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *  2. Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 *  IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 *  OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 *  IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 *  NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 *  THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <float.h>
#include <stdlib.h>

#include "vpcc_internal.h"

#define LEAF 10

typedef struct
{
	uint32_t child[2]; /* or the points of a leaf */
	int32_t low, high;
	int axis; /* -1 in a leaf */
} Node;

typedef struct
{
	int32_t low[3], high[3];
} Box;

struct VpccTree
{
	const int32_t *pos;
	uint32_t *order;
	Node *node;
	uint32_t nodes, room;
	Box box;
};

static int32_t at(const VpccTree *t, uint32_t i, int axis)
{
	return t->pos[3 * (size_t)i + axis];
}

static void range(const VpccTree *t, const uint32_t *order, uint32_t count, int axis, int32_t *low, int32_t *high)
{
	uint32_t i;
	*low = *high = at(t, order[0], axis);
	for (i = 1; i < count; i++)
	{
		const int32_t v = at(t, order[i], axis);
		if (v < *low)
			*low = v;
		if (v > *high)
			*high = v;
	}
}

/* moves the points below the cut to the front; how many there are */
static uint32_t partition(const VpccTree *t, uint32_t *order, uint32_t from, uint32_t count, int axis, int32_t cut, int equal)
{
	uint32_t left = from, right = count - 1;
	for (;;)
	{
		uint32_t keep;
		while ((left <= right) && (equal ? at(t, order[left], axis) <= cut : at(t, order[left], axis) < cut))
			left++;
		while (right && (left <= right) && (equal ? at(t, order[right], axis) > cut : at(t, order[right], axis) >= cut))
			right--;
		if ((left > right) || !right)
			break;
		keep = order[left];
		order[left] = order[right];
		order[right] = keep;
		left++;
		right--;
	}
	return left;
}

static uint32_t split(const VpccTree *t, uint32_t *order, uint32_t count, const Box *box, int *axis, int32_t *cut)
{
	int32_t span = 0, spread = -1, low, high, middle;
	uint32_t below, upto;
	int i;
	for (i = 0; i < 3; i++)
		if (box->high[i] - box->low[i] > span)
			span = box->high[i] - box->low[i];
	*axis = 0;
	for (i = 0; i < 3; i++)
	{
		if ((float)(box->high[i] - box->low[i]) > (1 - 0.00001f) * (float)span)
		{
			range(t, order, count, i, &low, &high);
			if (high - low > spread)
			{
				*axis = i;
				spread = high - low;
			}
		}
	}
	middle = (box->low[*axis] + box->high[*axis]) / 2;
	range(t, order, count, *axis, &low, &high);
	*cut = (middle < low) ? low : (middle > high) ? high : middle;
	below = partition(t, order, 0, count, *axis, *cut, 0);
	upto = partition(t, order, below, count, *axis, *cut, 1);
	if (below > count / 2)
		return below;
	if (upto < count / 2)
		return upto;
	return count / 2;
}

/* the node of some points; ~0 when memory lacks */
static uint32_t divide(VpccTree *t, uint32_t from, uint32_t to, Box *box)
{
	const uint32_t n = t->nodes;
	int i, axis;
	if (n == t->room)
	{
		const uint32_t room = t->room ? t->room * 2 : 1024;
		Node *more = (Node *)realloc(t->node, (size_t)room * sizeof(Node));
		if (!more)
			return ~0u;
		t->node = more;
		t->room = room;
	}
	t->nodes++;
	if (to - from <= LEAF)
	{
		for (i = 0; i < 3; i++)
			range(t, t->order + from, to - from, i, &box->low[i], &box->high[i]);
		t->node[n].axis = -1;
		t->node[n].child[0] = from;
		t->node[n].child[1] = to;
	}
	else
	{
		Box left = *box, right = *box;
		int32_t cut;
		const uint32_t middle = from + split(t, t->order + from, to - from, box, &axis, &cut);
		uint32_t a, b;
		left.high[axis] = cut;
		right.low[axis] = cut;
		a = divide(t, from, middle, &left);
		b = (a == ~0u) ? ~0u : divide(t, middle, to, &right);
		if (b == ~0u)
			return ~0u;
		t->node[n].axis = axis;
		t->node[n].child[0] = a;
		t->node[n].child[1] = b;
		t->node[n].low = left.high[axis];
		t->node[n].high = right.low[axis];
		for (i = 0; i < 3; i++)
		{
			box->low[i] = (left.low[i] < right.low[i]) ? left.low[i] : right.low[i];
			box->high[i] = (left.high[i] > right.high[i]) ? left.high[i] : right.high[i];
		}
	}
	return n;
}

VpccTree *vpcc_tree_new(const int32_t *pos, uint32_t count)
{
	VpccTree *t = (VpccTree *)calloc(1, sizeof(VpccTree));
	Box box;
	uint32_t i;
	int k;
	if (!t || !count)
	{
		free(t);
		return NULL;
	}
	t->pos = pos;
	t->order = (uint32_t *)malloc((size_t)count * sizeof(uint32_t));
	if (t->order)
	{
		for (i = 0; i < count; i++)
			t->order[i] = i;
		for (k = 0; k < 3; k++)
			range(t, t->order, count, k, &box.low[k], &box.high[k]);
		if (divide(t, 0, count, &box) != ~0u)
		{
			t->box = box;
			return t;
		}
	}
	vpcc_tree_free(t);
	return NULL;
}

void vpcc_tree_free(VpccTree *t)
{
	if (!t)
		return;
	free(t->order);
	free(t->node);
	free(t);
}

typedef struct
{
	const int32_t *point;
	uint32_t want, count, *index;
	double *dist;
	float side[3];
} Search;

static float square(int32_t a, int32_t b)
{
	const float d = (float)(a - b);
	return d * d;
}

static void descend(const VpccTree *t, Search *s, uint32_t n, float nearest)
{
	const Node *node = &t->node[n];
	const int axis = node->axis;
	float cut, keep;
	int first;
	if (axis < 0)
	{
		const double worst = s->dist[s->want - 1];
		uint32_t i, j;
		for (i = node->child[0]; i < node->child[1]; i++)
		{
			const uint32_t index = t->order[i];
			const double d = square(s->point[0], at(t, index, 0)) + square(s->point[1], at(t, index, 1)) + square(s->point[2], at(t, index, 2));
			if (d >= worst)
				continue;
			for (j = s->count; (j > 0) && (s->dist[j - 1] > d); j--)
			{
				if (j < s->want)
				{
					s->dist[j] = s->dist[j - 1];
					s->index[j] = s->index[j - 1];
				}
			}
			if (j < s->want)
			{
				s->dist[j] = d;
				s->index[j] = index;
			}
			if (s->count < s->want)
				s->count++;
		}
		return;
	}
	first = ((float)(s->point[axis] - node->low) + (float)(s->point[axis] - node->high)) >= 0;
	cut = square(s->point[axis], first ? node->low : node->high);
	descend(t, s, node->child[first], nearest);
	keep = s->side[axis];
	nearest = nearest + cut - keep;
	s->side[axis] = cut;
	if ((double)nearest <= s->dist[s->want - 1])
		descend(t, s, node->child[!first], nearest);
	s->side[axis] = keep;
}

uint32_t vpcc_tree_search(const VpccTree *t, const int32_t *point, uint32_t want, uint32_t *index, double *dist)
{
	Search s;
	float nearest = 0;
	int i;
	s.point = point;
	s.want = want;
	s.count = 0;
	s.index = index;
	s.dist = dist;
	dist[want - 1] = DBL_MAX;
	for (i = 0; i < 3; i++)
	{
		s.side[i] = 0;
		if (point[i] < t->box.low[i])
			s.side[i] = square(point[i], t->box.low[i]);
		if (point[i] > t->box.high[i])
			s.side[i] = square(point[i], t->box.high[i]);
		nearest += s.side[i];
	}
	descend(t, &s, 0, nearest);
	return s.count;
}
