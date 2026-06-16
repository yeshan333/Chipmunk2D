/*
 * Reproduce: QHullReduce dynamic-stack-buffer-overflow
 *
 * cpPolyShapeInit allocates exactly count cpVect via alloca, then calls
 * cpConvexHull in-place.  When QHullPartition puts all vertices on the
 * left (left_count == count), verts[left_count] reads 16 bytes past
 * the alloca redzone.
 *
 * This test replicates set_as_sector() from horse_world:
 *   SHAPE_SECTOR, ox=0, oy=0, radius=2, angle=120, angle_offset=300
 *   polygon_count=5, max_vertices=8, first sub-polygon (angle_now=0)
 *
 * Build & run:
 *   cc -fsanitize=address -fno-omit-frame-pointer -g -O0 \
 *      -I include test_qhull_oob.c src/chipmunk.c src/cpPolyShape.c \
 *      src/cpShape.c src/cpBody.c src/cpSpace.c src/cpArbiter.c     \
 *      src/cpArray.c src/cpHashSet.c src/cpBBTree.c                 \
 *      src/cpSpatialIndex.c src/cpCollision.c src/cpSpaceStep.c     \
 *      src/cpSpaceComponent.c src/cpSpaceQuery.c src/cpConstraint.c \
 *      src/cpSpaceHash.c src/cpSweep1D.c src/cpRobust.c            \
 *      -o test_qhull_oob -lm
 *   ./test_qhull_oob
 */
#include <stdio.h>
#include <math.h>
#include "chipmunk/chipmunk.h"

#ifndef CP_PI
#define CP_PI 3.14159265358979323846
#endif

int main(void)
{
    const float ox = 0.0f, oy = 0.0f;
    const float radius = 2.0f;
    const float angle = 120.0f;
    const float angle_offset = 300.0f;
    const int polygon_count = 5;
    const int max_vertices = 8;
    float angle_now = 0.0f;

    cpVect vertices[8];

    vertices[0].x = ox;
    vertices[0].y = oy;

    float step = angle / (polygon_count * (max_vertices - 2));
    for (int j = 0; j <= max_vertices - 2; j++) {
        float dt = angle_now + angle_offset + j * step;
        float x = cosf(dt * (float)CP_PI / 180.0f) * radius + ox;
        float y = sinf(dt * (float)CP_PI / 180.0f) * radius + oy;
        vertices[j + 1].x = x;
        vertices[j + 1].y = y;
    }

    printf("Input vertices (%d):\n", max_vertices);
    for (int i = 0; i < max_vertices; i++) {
        printf("  [%d] (%.6f, %.6f)\n", i, vertices[i].x, vertices[i].y);
    }

    cpSpace *space = cpSpaceNew();
    cpBody *body = cpSpaceAddBody(space, cpBodyNewStatic());

    printf("\nCalling cpPolyShapeNew (goes through alloca path) ...\n");
    cpShape *shape = cpPolyShapeNew(body, max_vertices, vertices,
                                     cpTransformIdentity, 0.0);

    if (shape) {
        printf("Shape created, poly count = %d\n", cpPolyShapeGetCount(shape));
        cpShapeFree(shape);
    } else {
        printf("Shape creation returned NULL\n");
    }

    cpSpaceRemoveBody(space, body);
    cpSpaceFree(space);
    cpBodyFree(body);

    printf("\nIf you see this, ASan did not detect the overflow.\n");
    return 0;
}
