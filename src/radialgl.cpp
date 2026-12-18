/*
 *  Radial GL
 *
 *  Copyright (C) 2027 Harlan Murphy
 *  Orbis Software - orbisoftware@gmail.com
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */

//
// Controls:
//   - Mouse wheel: zoom (or +/- keys if wheel not supported)
//   - Left drag: pan
//   - Middle (third) mouse-button drag: rotate around the hierarchy center
//   - L: toggle leaf-only labels
//   - F: toggle fullscreen
//   - < / >: rotate left/right around the hierarchy center
//   - Click a circle at a node capsule's outer end: expand/collapse its children
//   - E: expand the base node and every child node
//   - C: collapse the base node and every child node
//   - R: toggle rotation animation (around Z)
//   - [ / ]: rotation speed down/up
//   - T: toggle "constant screen-size" labels (scale ~ 1/g_zoom)
//   - ESC: quit

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <memory>
#include <cmath>
#include <algorithm>

#include "tinyxml2.h"

#include <GL/glut.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ---------------------------- Config ----------------------------

static bool LABEL_LEAVES_ONLY = false;    // press 'L' to toggle all labels
static float RADIUS_STEP = 35.0f;    // distance per depth
static float RADIUS_SCALE_FACTOR = 1.0f;  // shrink or expand. nominal value 1.0

// Links
static bool LINKS_CURVED = true;    // press 'C' to toggle
static int BEZIER_SAMPLES = 28;     // segments per edge curve (if LINKS_CURVED)

// Stroke text (rotatable)
static void *LABEL_STROKE_FONT = GLUT_STROKE_ROMAN;
static float LABEL_STROKE_SCALE = 0.020f; // world scaling; tune for your data
static float LABEL_RADIAL_PAD = 3.0f; // gap from radial node position to capsule
static bool LABEL_CONST_SCREEN_SIZE = false; // if true: scale ~ 1/g_zoom

// Label capsules and collision-free layout
static float CAPSULE_TEXT_HEIGHT = 119.05f; // nominal GLUT stroke-font height
static float CAPSULE_HPAD = 2.5f;    // horizontal padding in world units
static float CAPSULE_VPAD = 0.8f;    // vertical padding in world units
static float CAPSULE_GAP = 2.0f;    // minimum space between capsules
static int CAPSULE_ARC_SEGS = 14;      // segments in each rounded end
static constexpr float DISC_RADIUS = 1.0f;  // expand/collapse circle radius
static constexpr float DISC_GAP = 1.5f;  // circle gap beyond the capsule
static constexpr float KEY_ROTATE_STEP_DEG = 10.0f;

// Base view height in world units (used for ortho & pixel->world conversion)
static float BASE_HALF_H = 400.0f;

// ---------------------------- Data Model ----------------------------

struct Node {
	std::string id;
	std::string text;
	Node *parent = nullptr;
	std::vector<std::unique_ptr<Node>> children;
	bool expanded = false; // All nodes begin collapsed; the disclosure circle toggles children.

	int depth = 0;
	int leafCount = 0;

	float angle = 0.0f;     // radians
	float radius = 0.0f;    // world units
	float x = 0.0f, y = 0.0f;
};

static int g_autoId = 1;
static std::unique_ptr<Node> g_root;

// ---------------------------- Window / Camera / Interaction ----------------------------

static int g_winW = 1000;
static int g_winH = 900;

static float g_zoom = 1.0f;
static float g_panX = 0.0f, g_panY = 0.0f;

static bool g_dragging = false;
static int g_lastMouseX = 0, g_lastMouseY = 0;

static bool g_rotating = false;
static float g_lastRotateAngle = 0.0f;

// Fullscreen
static bool g_fullscreen = false;
static int g_winX = 100, g_winY = 100;               // restore position
static int g_winW_prev = 1000, g_winH_prev = 900;    // restore size

// Rotation animation around Z
static bool g_rotateAnim = false;
static float g_rotDeg = 0.0f;
static float g_rotDegPerSec = 15.0f;
static int g_lastTimeMs = 0;

// ---------------------------- Helpers ----------------------------

static float radiansToDegrees(float r) {
	return r * (180.0f / float(M_PI));
}
static float degreesToRadians(float d) {
	return d * (float(M_PI) / 180.0f);
}

static void hierarchyCenterScreen(float &centerX, float &centerY) {
	float halfH = BASE_HALF_H / g_zoom;
	float aspect = float(g_winW) / float(std::max(1, g_winH));
	float halfW = halfH * aspect;

	// The hierarchy root is at model-space (0,0).  The camera translation
	// moves that point to (-g_panX,-g_panY) before projection.
	float centerWorldX = -g_panX;
	float centerWorldY = -g_panY;

	centerX = ((centerWorldX + halfW) / (2.0f * halfW)) * float(g_winW);
	centerY = ((halfH - centerWorldY) / (2.0f * halfH)) * float(g_winH);
}

static float mouseAngleAroundHierarchyCenter(int x, int y) {
	float centerX, centerY;
	hierarchyCenterScreen(centerX, centerY);

	// GLUT mouse Y increases downward, so invert it for a conventional angle.
	return std::atan2(centerY - float(y), float(x) - centerX);
}

// ---------------------------- Stroke Text (aligned & rotatable) ----------------------------

enum class TextAlign {
	Start, Center, End
};

// Approximate stroke text width in *stroke units* (pre-scale).
static float strokeTextWidth(void *font, const std::string &s) {
	float w = 0.0f;
	for (unsigned char c : s)
		w += float(glutStrokeWidth(font, c));
	return w;
}

struct CapsuleGeometry {
	float cx = 0.0f, cy = 0.0f;
	float angleDeg = 0.0f;
	float halfLength = 0.0f;
	float halfHeight = 0.0f;
	float textScale = 0.0f;
};

static bool nodeHasVisibleCapsule(const Node *n) {
	return n == g_root.get() || !LABEL_LEAVES_ONLY || n->children.empty();
}

static float currentLabelScale() {
	return LABEL_CONST_SCREEN_SIZE ?
			(LABEL_STROKE_SCALE / g_zoom) : LABEL_STROKE_SCALE;
}

static void capsuleSize(const Node *n, float &halfLength, float &halfHeight) {
	float scale = currentLabelScale();
	float textWidth = strokeTextWidth(LABEL_STROKE_FONT, n->text) * scale;
	halfHeight = 0.5f * CAPSULE_TEXT_HEIGHT * scale + CAPSULE_VPAD;
	halfLength = std::max(halfHeight, 0.5f * textWidth + CAPSULE_HPAD);
}

static CapsuleGeometry capsuleGeometry(const Node *n) {
	CapsuleGeometry c;
	c.textScale = currentLabelScale();
	capsuleSize(n, c.halfLength, c.halfHeight);

	if (n == g_root.get()) {
		c.cx = 0.0f;
		c.cy = 0.0f;
		// Counter-rotate so the root capsule remains horizontal on screen.
		c.angleDeg = -g_rotDeg;
	} else {
		float dx = std::cos(n->angle);
		float dy = std::sin(n->angle);
		c.cx = n->x + dx * (LABEL_RADIAL_PAD + c.halfLength);
		c.cy = n->y + dy * (LABEL_RADIAL_PAD + c.halfLength);
		c.angleDeg = radiansToDegrees(n->angle);
	}
	return c;
}

static void emitCapsuleBoundary(float halfLength, float halfHeight) {
	float straightHalf = std::max(0.0f, halfLength - halfHeight);
	for (int i = 0; i <= CAPSULE_ARC_SEGS; ++i) {
		float a = -0.5f * float(M_PI)
				+ float(M_PI) * float(i) / float(CAPSULE_ARC_SEGS);
		glVertex2f(straightHalf + std::cos(a) * halfHeight,
				std::sin(a) * halfHeight);
	}
	for (int i = 0; i <= CAPSULE_ARC_SEGS; ++i) {
		float a = 0.5f * float(M_PI)
				+ float(M_PI) * float(i) / float(CAPSULE_ARC_SEGS);
		glVertex2f(-straightHalf + std::cos(a) * halfHeight,
				std::sin(a) * halfHeight);
	}
}

static void drawFilledCapsuleLocal(float halfLength, float halfHeight) {
	// The capsule boundary is convex. Fill it directly from its perimeter so
	// OpenGL does not create a spurious center-to-boundary triangle.
	glBegin(GL_POLYGON);
	emitCapsuleBoundary(halfLength, halfHeight);
	glEnd();
}

static void drawCapsuleOutlineLocal(float halfLength, float halfHeight) {
	glBegin(GL_LINE_LOOP);
	emitCapsuleBoundary(halfLength, halfHeight);
	glEnd();
}

// ---------------------------- XML Parsing (FreeMind) ----------------------------

static std::string getAttr(tinyxml2::XMLElement *el, const char *name) {
	const char *v = el->Attribute(name);
	return v ? std::string(v) : std::string();
}

static std::unique_ptr<Node> parseNode(tinyxml2::XMLElement *xmlNode,
		Node *parent) {
	auto n = std::make_unique<Node>();
	n->parent = parent;

	n->text = getAttr(xmlNode, "TEXT");
	n->id = getAttr(xmlNode, "ID");

	if (n->id.empty())
		n->id = "auto_" + std::to_string(g_autoId++);
	if (n->text.empty())
		n->text = n->id;

	for (tinyxml2::XMLElement *c = xmlNode->FirstChildElement("node"); c;
			c = c->NextSiblingElement("node")) {
		auto child = parseNode(c, n.get());
		n->children.insert(n->children.begin(), std::move(child));
	}
	return n;
}

// Set the expanded state of the base node and every descendant.
static void setExpandedRecursive(Node *n, bool expanded) {
	n->expanded = expanded;
	for (auto &ch : n->children)
		setExpandedRecursive(ch.get(), expanded);
}

static std::unique_ptr<Node> loadFreeMind(const char *path) {
	tinyxml2::XMLDocument doc;
	if (doc.LoadFile(path) != tinyxml2::XML_SUCCESS) {
		std::fprintf(stderr, "Failed to load %s\n", path);
		return nullptr;
	}

	auto *mapEl = doc.FirstChildElement("map");
	if (!mapEl) {
		std::fprintf(stderr, "No <map> element.\n");
		return nullptr;
	}

	auto *rootEl = mapEl->FirstChildElement("node");
	if (!rootEl) {
		std::fprintf(stderr, "No root <node> element.\n");
		return nullptr;
	}

	return parseNode(rootEl, nullptr);
}

// ---------------------------- Layout ----------------------------

static int computeDepthAndLeaves(Node *n, int depth) {
	n->depth = depth;
	if (n->children.empty()) {
		n->leafCount = 1;
		return 1;
	}

	if (!n->expanded) {
		n->leafCount = 1;
		return 1;
	}

	int sum = 0;
	for (auto &ch : n->children)
		sum += computeDepthAndLeaves(ch.get(), depth + 1);
	n->leafCount = std::max(1, sum);
	return n->leafCount;
}

static void assignAngles(Node *n, float a0, float a1) {
	n->angle = 0.5f * (a0 + a1);
	if (n->children.empty() || !n->expanded)
		return;

	float span = a1 - a0;
	float cur = a0;
	int totalLeaves = 0;
	for (auto &ch : n->children)
		totalLeaves += ch->leafCount;
	totalLeaves = std::max(1, totalLeaves);

	for (auto &ch : n->children) {
		float frac = float(ch->leafCount) / float(totalLeaves);
		float next = cur + span * frac;
		assignAngles(ch.get(), cur, next);
		cur = next;
	}
}

static void collectNodesByDepth(Node *n,
		std::vector<std::vector<Node*>> &levels) {
	if (int(levels.size()) <= n->depth)
		levels.resize(n->depth + 1);
	if (nodeHasVisibleCapsule(n))
		levels[n->depth].push_back(n);
	if (n->expanded)
		for (auto &ch : n->children)
			collectNodesByDepth(ch.get(), levels);
}

static void setLevelRadius(const std::vector<Node*> &level, float radius) {
	for (Node *n : level) {
		n->radius = radius;
		n->x = std::cos(n->angle) * radius;
		n->y = std::sin(n->angle) * radius;
	}
}

// Return a ring radius that keeps the bounding circles of every capsule on the
// level separated by CAPSULE_GAP. A capsule is fully contained by a circle whose
// radius is its half-length, so disjoint circles guarantee disjoint capsules.
static float collisionFreeLevelRadius(const std::vector<Node*> &level,
		float minimumRadius) {
	float requiredRadius = minimumRadius;

	for (size_t i = 0; i < level.size(); ++i) {
		float li, hi;
		capsuleSize(level[i], li, hi);
		float ai = LABEL_RADIAL_PAD + li;

		for (size_t j = i + 1; j < level.size(); ++j) {
			float lj, hj;
			capsuleSize(level[j], lj, hj);
			float aj = LABEL_RADIAL_PAD + lj;

			float delta = std::fabs(level[i]->angle - level[j]->angle);
			delta = std::fmod(delta, 2.0f * float(M_PI));
			if (delta > float(M_PI))
				delta = 2.0f * float(M_PI) - delta;

			float cosine = std::cos(delta);
			float q = 1.0f - cosine;
			float separation = li + lj + CAPSULE_GAP;

			// |(R+ai)ui - (R+aj)uj|^2 >= separation^2.
			// Solve the resulting quadratic and retain its positive root.
			if (q > 1.0e-8f) {
				float A = 2.0f * q;
				float B = 2.0f * (ai + aj) * q;
				float C = ai * ai + aj * aj - 2.0f * ai * aj * cosine
						- separation * separation;
				float discriminant = B * B - 4.0f * A * C;
				if (discriminant > 0.0f) {
					float root = (-B + std::sqrt(discriminant)) / (2.0f * A);
					requiredRadius = std::max(requiredRadius, root);
				}
			} else {
				// Distinct tree sectors should not have identical angles. This
				// conservative fallback still avoids silently accepting overlap.
				requiredRadius = std::max(requiredRadius, 1000000.0f);
			}
		}
	}
	return requiredRadius + 0.01f;
}

// Raise a candidate ring only as far as needed to clear capsules already
// placed on inner rings. Unlike the old outer-envelope method, this tests each
// actual capsule pair, so a long label affects only capsules near its angle.
static float collisionFreeAgainstInnerRings(const std::vector<Node*> &level,
		const std::vector<Node*> &placed, float minimumRadius) {
	float requiredRadius = minimumRadius;

	for (Node *current : level) {
		float currentHalfLength, currentHalfHeight;
		capsuleSize(current, currentHalfLength, currentHalfHeight);
		float currentOffset = LABEL_RADIAL_PAD + currentHalfLength;

		for (Node *inner : placed) {
			float innerHalfLength, innerHalfHeight;
			capsuleSize(inner, innerHalfLength, innerHalfHeight);

			// Root capsule is centered at the origin. Other capsule centers are
			// on their node ray, beyond the node by pad + half-length.
			float innerCenterRadius = 0.0f;
			if (inner != g_root.get()) {
				innerCenterRadius = inner->radius + LABEL_RADIAL_PAD
						+ innerHalfLength;
			}

			float delta = std::fabs(current->angle - inner->angle);
			delta = std::fmod(delta, 2.0f * float(M_PI));
			if (delta > float(M_PI))
				delta = 2.0f * float(M_PI) - delta;

			float cosine = std::cos(delta);
			float sine = std::sin(delta);
			float separation = currentHalfLength + innerHalfLength
					+ CAPSULE_GAP;

			// Let s be the current capsule-center radius. The nonintersection
			// condition is |s*u - innerCenterRadius*v| >= separation. If the
			// radial ray crosses the inner bounding circle, use the farther
			// quadratic root; otherwise this pair imposes no extra spacing.
			float radicand = separation * separation
					- innerCenterRadius * innerCenterRadius * sine * sine;
			if (radicand > 0.0f) {
				float centerRoot = innerCenterRadius * cosine
						+ std::sqrt(radicand);
				float nodeRoot = centerRoot - currentOffset;
				requiredRadius = std::max(requiredRadius, nodeRoot);
			}
		}
	}

	return requiredRadius + 0.01f;
}

static void assignHiddenNodePositions(Node *n,
		const std::vector<float> &levelRadii) {
	if (n->depth < int(levelRadii.size())) {
		n->radius = levelRadii[n->depth];
		n->x = std::cos(n->angle) * n->radius;
		n->y = std::sin(n->angle) * n->radius;
	}
	if (n->expanded)
		for (auto &ch : n->children)
			assignHiddenNodePositions(ch.get(), levelRadii);
}

static void computeLayout() {
	computeDepthAndLeaves(g_root.get(), 0);
	assignAngles(g_root.get(), 0.0f, 2.0f * float(M_PI));

	std::vector<std::vector<Node*>> levels;
	collectNodesByDepth(g_root.get(), levels);
	std::vector<float> levelRadii(levels.size(), 0.0f);
	std::vector<Node*> placedCapsules;

	if (!levels.empty()) {
		setLevelRadius(levels[0], 0.0f);
		placedCapsules.insert(placedCapsules.end(), levels[0].begin(),
				levels[0].end());
	}

	for (size_t depth = 1; depth < levels.size(); ++depth) {
		// Keep a recognizable base ring interval, then add only the extra
		// distance required by actual capsule pairs. This is substantially more
		// compact than placing every ring outside the longest prior capsule.
		float minimumRadius = levelRadii[depth - 1] + RADIUS_STEP;
		float radius = collisionFreeLevelRadius(levels[depth], minimumRadius);
		radius = collisionFreeAgainstInnerRings(levels[depth], placedCapsules,
				radius);
		radius = radius * RADIUS_SCALE_FACTOR;

		levelRadii[depth] = radius;
		setLevelRadius(levels[depth], radius);
		placedCapsules.insert(placedCapsules.end(), levels[depth].begin(),
				levels[depth].end());
	}

	// Hidden internal labels still need node coordinates for their links.
	assignHiddenNodePositions(g_root.get(), levelRadii);
}

// ---------------------------- Link Drawing ----------------------------

static void bezier3(float p0x, float p0y, float p1x, float p1y, float p2x,
		float p2y, float p3x, float p3y, float t, float &outx, float &outy) {
	float u = 1.0f - t;
	float b0 = u * u * u;
	float b1 = 3 * u * u * t;
	float b2 = 3 * u * t * t;
	float b3 = t * t * t;
	outx = b0 * p0x + b1 * p1x + b2 * p2x + b3 * p3x;
	outy = b0 * p0y + b1 * p1y + b2 * p2y + b3 * p3y;
}

static void capsuleEndpoint(const CapsuleGeometry &c, float sign, float &x,
		float &y) {
	float a = degreesToRadians(c.angleDeg);
	x = c.cx + sign * std::cos(a) * c.halfLength;
	y = c.cy + sign * std::sin(a) * c.halfLength;
}

static void edgeStartPoint(const Node *parent, const Node *child, float &x,
		float &y) {
	if (!nodeHasVisibleCapsule(parent)) {
		x = parent->x;
		y = parent->y;
		return;
	}

	CapsuleGeometry c = capsuleGeometry(parent);
	if (parent != g_root.get()) {
		capsuleEndpoint(c, 1.0f, x, y);
		return;
	}

	float axisX = std::cos(degreesToRadians(c.angleDeg));
	float axisY = std::sin(degreesToRadians(c.angleDeg));
	float towardChild = axisX * std::cos(child->angle)
			+ axisY * std::sin(child->angle);
	capsuleEndpoint(c, towardChild >= 0.0f ? 1.0f : -1.0f, x, y);
}

static void edgeEndPoint(const Node *child, float &x, float &y) {
	if (!nodeHasVisibleCapsule(child)) {
		x = child->x;
		y = child->y;
		return;
	}
	CapsuleGeometry c = capsuleGeometry(child);
	capsuleEndpoint(c, -1.0f, x, y);
}

static void drawLinkStraight(const Node *parent, const Node *child) {
	float p0x, p0y, p3x, p3y;
	edgeStartPoint(parent, child, p0x, p0y);
	edgeEndPoint(child, p3x, p3y);
	glBegin(GL_LINES);
	glVertex2f(p0x, p0y);
	glVertex2f(p3x, p3y);
	glEnd();
}

static void drawLinkBezier(const Node *parent, const Node *child) {
	float p0x, p0y, p3x, p3y;
	edgeStartPoint(parent, child, p0x, p0y);
	edgeEndPoint(child, p3x, p3y);

	float vx = p3x - p0x;
	float vy = p3y - p0y;
	float distance = std::sqrt(vx * vx + vy * vy);
	float handle = std::min(0.45f * distance, 0.55f * RADIUS_STEP);
	float parentAngle = (parent == g_root.get()) ? child->angle : parent->angle;

	float p1x = p0x + std::cos(parentAngle) * handle;
	float p1y = p0y + std::sin(parentAngle) * handle;
	float p2x = p3x - std::cos(child->angle) * handle;
	float p2y = p3y - std::sin(child->angle) * handle;

	glBegin(GL_LINE_STRIP);
	for (int i = 0; i <= BEZIER_SAMPLES; ++i) {
		float t = float(i) / float(BEZIER_SAMPLES);
		float x, y;
		bezier3(p0x, p0y, p1x, p1y, p2x, p2y, p3x, p3y, t, x, y);
		glVertex2f(x, y);
	}
	glEnd();
}

static void drawEdgesRecursive(const Node *n) {
	if (!n->expanded)
		return;
	for (const auto &ch : n->children) {
		glColor4f(0.45f, 0.45f, 0.45f, 0.55f);
		glLineWidth(1.0f);
		if (LINKS_CURVED)
			drawLinkBezier(n, ch.get());
		else
			drawLinkStraight(n, ch.get());
		drawEdgesRecursive(ch.get());
	}
}

// ---------------------------- Capsule and Label Drawing ----------------------------

static void drawCapsuleAndLabel(const Node *n) {
	if (!nodeHasVisibleCapsule(n))
		return;

	CapsuleGeometry c = capsuleGeometry(n);
	float screenAngleRad = n->angle + degreesToRadians(g_rotDeg);
	bool flipText = n != g_root.get() && std::cos(screenAngleRad) < 0.0f;

	glPushMatrix();
	glTranslatef(c.cx, c.cy, 0.0f);
	glRotatef(c.angleDeg, 0.0f, 0.0f, 1.0f);

	glColor4f(66.0f / 255.0f, 139.0f / 255.0f, 202.0f / 255.0f, 1.0f);
	drawFilledCapsuleLocal(c.halfLength, c.halfHeight);
	glColor4f(0.28f, 0.28f, 0.28f, 1.0f);
	glLineWidth(1.0f);
	drawCapsuleOutlineLocal(c.halfLength, c.halfHeight);

	glColor4f(1.0f, 1.0f, 1.0f, 1.0f);
	if (flipText)
		glRotatef(180.0f, 0.0f, 0.0f, 1.0f);
	float w = strokeTextWidth(LABEL_STROKE_FONT, n->text);
	glScalef(c.textScale, c.textScale, 1.0f);
	glTranslatef(-0.5f * w, -0.35f * CAPSULE_TEXT_HEIGHT, 0.0f);
	for (unsigned char ch : n->text)
		glutStrokeCharacter(LABEL_STROKE_FONT, ch);
	glPopMatrix();
}

static void drawLabelsRecursive(const Node *n) {
	drawCapsuleAndLabel(n);
	if (n->expanded)
		for (const auto &ch : n->children)
			drawLabelsRecursive(ch.get());
}

// The incoming edge to a non-root capsule attaches at its negative local X end.
// Place the disclosure circle at the opposite, outward-facing end. The root has
// no incoming edge, so its circle uses the positive end of its horizontal capsule.
static void disclosureCircleCenter(const Node *n, float &cx, float &cy) {
	CapsuleGeometry c = capsuleGeometry(n);
	float a = degreesToRadians(c.angleDeg);
	float distance = c.halfLength + DISC_GAP + DISC_RADIUS;
	cx = c.cx + std::cos(a) * distance;
	cy = c.cy + std::sin(a) * distance;
}

static void drawDisclosureCirclesRecursive(const Node *n) {
	if (!n->children.empty() && nodeHasVisibleCapsule(n)) {
		float cx, cy;
		disclosureCircleCenter(n, cx, cy);
		glColor4f(0.12f, 0.12f, 0.12f, 1.0f);
		glBegin(GL_TRIANGLE_FAN);
		glVertex2f(cx, cy);
		for (int i = 0; i <= 16; ++i) {
			float a = 2.0f * float(M_PI) * float(i) / 16.0f;
			glVertex2f(cx + DISC_RADIUS * std::cos(a),
					cy + DISC_RADIUS * std::sin(a));
		}
		glEnd();
	}
	if (n->expanded)
		for (const auto &ch : n->children)
			drawDisclosureCirclesRecursive(ch.get());
}

static Node* disclosureCircleAt(Node *n, float x, float y) {
	if (!n->children.empty() && nodeHasVisibleCapsule(n)) {
		float cx, cy;
		disclosureCircleCenter(n, cx, cy);
		float dx = x - cx, dy = y - cy;
		if (dx * dx + dy * dy <= DISC_RADIUS * DISC_RADIUS)
			return n;
	}
	if (n->expanded) {
		for (auto &ch : n->children) {
			if (Node *hit = disclosureCircleAt(ch.get(), x, y))
				return hit;
		}
	}
	return nullptr;
}

static void screenToModel(int mouseX, int mouseY, float &modelX,
		float &modelY) {
	float aspect = float(g_winW) / float(std::max(1, g_winH));
	float halfH = BASE_HALF_H / g_zoom;
	float halfW = halfH * aspect;
	float viewX = -halfW
			+ 2.0f * halfW * float(mouseX) / float(std::max(1, g_winW));
	float viewY = halfH
			- 2.0f * halfH * float(mouseY) / float(std::max(1, g_winH));

	// Undo the model-view translation, then undo graph rotation.
	float rx = viewX + g_panX;
	float ry = viewY + g_panY;
	float a = degreesToRadians(-g_rotDeg);
	modelX = std::cos(a) * rx - std::sin(a) * ry;
	modelY = std::sin(a) * rx + std::cos(a) * ry;
}

// ---------------------------- Rendering ----------------------------

static void setupOrtho() {
	glMatrixMode(GL_PROJECTION);
	glLoadIdentity();

	float aspect = (g_winH != 0) ? float(g_winW) / float(g_winH) : 1.0f;
	float halfH = BASE_HALF_H / g_zoom;
	float halfW = halfH * aspect;

	glOrtho(-halfW, halfW, -halfH, halfH, -1, 1);

	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();

	glTranslatef(-g_panX, -g_panY, 0.0f);
	glRotatef(g_rotDeg, 0.0f, 0.0f, 1.0f);
}

static void display() {
	glClearColor(1, 1, 1, 1);
	glClear(GL_COLOR_BUFFER_BIT);

	setupOrtho();

	drawEdgesRecursive(g_root.get());
	drawLabelsRecursive(g_root.get());
	drawDisclosureCirclesRecursive(g_root.get());

	glutSwapBuffers();
}

// ---------------------------- Animation ----------------------------

static void idle() {
	if (!g_rotateAnim)
		return;

	int now = glutGet(GLUT_ELAPSED_TIME);
	if (g_lastTimeMs == 0)
		g_lastTimeMs = now;

	int dtMs = now - g_lastTimeMs;
	g_lastTimeMs = now;

	float dt = float(dtMs) / 1000.0f;
	g_rotDeg += g_rotDegPerSec * dt;

	if (g_rotDeg >= 360.0f)
		g_rotDeg -= 360.0f;
	if (g_rotDeg < 0.0f)
		g_rotDeg += 360.0f;

	glutPostRedisplay();
}

// ---------------------------- Interaction ----------------------------

static void reshape(int w, int h) {
	g_winW = std::max(1, w);
	g_winH = std::max(1, h);
	glViewport(0, 0, g_winW, g_winH);
	glutPostRedisplay();
}

static void keyboard(unsigned char key, int, int) {
	if (key == 27)
		std::exit(0); // ESC

	if (key == '+' || key == '=') {
		g_zoom = std::min(20.0f, g_zoom * 1.1f);
		if (LABEL_CONST_SCREEN_SIZE)
			computeLayout();
	}
	if (key == '-' || key == '_') {
		g_zoom = std::max(0.1f, g_zoom * 0.9f);
		if (LABEL_CONST_SCREEN_SIZE)
			computeLayout();
	}

	if (key == 'l' || key == 'L') {
		LABEL_LEAVES_ONLY = !LABEL_LEAVES_ONLY;
		computeLayout();
	}

	if (key == '.')
		g_rotDeg -= KEY_ROTATE_STEP_DEG;
	if (key == ',')
		g_rotDeg += KEY_ROTATE_STEP_DEG;
	while (g_rotDeg >= 360.0f)
		g_rotDeg -= 360.0f;
	while (g_rotDeg < 0.0f)
		g_rotDeg += 360.0f;

	if (key == 'e' || key == 'E') {
		setExpandedRecursive(g_root.get(), true);
		computeLayout();
	}
	if (key == 'c' || key == 'C') {
		setExpandedRecursive(g_root.get(), false);
		computeLayout();
	}

	// Fullscreen toggle
	if (key == 'f' || key == 'F') {
		if (!g_fullscreen) {
			g_fullscreen = true;
			g_winW_prev = g_winW;
			g_winH_prev = g_winH;
			g_winX = glutGet(GLUT_WINDOW_X);
			g_winY = glutGet(GLUT_WINDOW_Y);
			glutFullScreen();
		} else {
			g_fullscreen = false;
			glutReshapeWindow(g_winW_prev, g_winH_prev);
			glutPositionWindow(g_winX, g_winY);
		}
	}

	// Rotation animation toggle
	if (key == 'r' || key == 'R') {
		g_rotateAnim = !g_rotateAnim;
		g_lastTimeMs = 0;
	}

	// Rotation speed adjust
	if (key == '[')
		g_rotDegPerSec = std::max(0.0f, g_rotDegPerSec - 5.0f);
	if (key == ']')
		g_rotDegPerSec = std::min(360.0f, g_rotDegPerSec + 5.0f);

	// Toggle constant screen-size labels
	if (key == 't' || key == 'T') {
		LABEL_CONST_SCREEN_SIZE = !LABEL_CONST_SCREEN_SIZE;
		computeLayout();
	}

	glutPostRedisplay();
}

static void mouse(int button, int state, int x, int y) {
	if (state == GLUT_DOWN && button == GLUT_LEFT_BUTTON) {
		float modelX, modelY;
		screenToModel(x, y, modelX, modelY);
		if (Node *hit = disclosureCircleAt(g_root.get(), modelX, modelY)) {
			hit->expanded = !hit->expanded;
			computeLayout();
			glutPostRedisplay();
			return;
		}
	}

	if (button == GLUT_MIDDLE_BUTTON) {
		if (state == GLUT_DOWN) {
			g_dragging = true;
			g_lastMouseX = x;
			g_lastMouseY = y;
		} else {
			g_dragging = false;
		}
	}

	if (button == GLUT_RIGHT_BUTTON) {
		if (state == GLUT_DOWN) {
			g_rotating = true;
			g_lastRotateAngle = mouseAngleAroundHierarchyCenter(x, y);
		} else {
			g_rotating = false;
		}
	}

	// Mouse wheel (FreeGLUT uses buttons 3/4)
	if (state == GLUT_DOWN) {
		if (button == 3) {
			g_zoom = std::min(20.0f, g_zoom * 1.1f);
			if (LABEL_CONST_SCREEN_SIZE)
				computeLayout();
			glutPostRedisplay();
		} else if (button == 4) {
			g_zoom = std::max(0.1f, g_zoom * 0.9f);
			if (LABEL_CONST_SCREEN_SIZE)
				computeLayout();
			glutPostRedisplay();
		}
	}
}

static void motion(int x, int y) {
	if (g_rotating) {
		float angle = mouseAngleAroundHierarchyCenter(x, y);
		float delta = angle - g_lastRotateAngle;

		// Keep the change continuous when the cursor crosses the +/-pi seam.
		while (delta > float(M_PI))
			delta -= 2.0f * float(M_PI);
		while (delta < -float(M_PI))
			delta += 2.0f * float(M_PI);

		g_rotDeg += radiansToDegrees(delta);
		while (g_rotDeg >= 360.0f)
			g_rotDeg -= 360.0f;
		while (g_rotDeg < 0.0f)
			g_rotDeg += 360.0f;

		g_lastRotateAngle = angle;
		glutPostRedisplay();
		return;
	}

	if (!g_dragging)
		return;

	int dx = x - g_lastMouseX;
	int dy = y - g_lastMouseY;
	g_lastMouseX = x;
	g_lastMouseY = y;

	float viewHalfH = BASE_HALF_H / g_zoom;
	float worldPerPixel = (2.0f * viewHalfH) / float(std::max(1, g_winH));

	g_panX -= float(dx) * worldPerPixel;
	g_panY += float(dy) * worldPerPixel;

	glutPostRedisplay();
}

// ---------------------------- Main ----------------------------

int main(int argc, char **argv) {
	const char *path = (argc >= 2) ? argv[1] : "example.mm";

	g_root = loadFreeMind(path);
	if (!g_root)
		return 1;

	glutInit(&argc, argv);
	glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGBA);
	glutInitWindowSize(g_winW, g_winH);
	glutInitWindowPosition(g_winX, g_winY);
	glutCreateWindow("FreeMind Radial Hierarchy (Legacy OpenGL + GLUT)");

	computeLayout();

	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

	glEnable(GL_LINE_SMOOTH);
	glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);

	glutDisplayFunc(display);
	glutReshapeFunc(reshape);
	glutKeyboardFunc(keyboard);
	glutMouseFunc(mouse);
	glutMotionFunc(motion);
	glutIdleFunc(idle);

	glutMainLoop();
	return 0;
}
