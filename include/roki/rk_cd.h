/* RoKi - Robot Kinetics library
 * Copyright (C) 1998 Tomomichi Sugihara (Zhidao)
 *
 * rk_cd - collision detection
 * contributer: 2014-2015 Ken'ya Tanaka
 * contributer: 2014-2015 Naoki Wakisaka
 */

#ifndef __RK_CD_H__
#define __RK_CD_H__

#include <roki/rk_chain.h>

/*! \brief type to classify stationary or movable shape */
typedef enum{ RK_CD_CELL_STAT, RK_CD_CELL_MOVE } rkCDCellType;

/*! \struct rkCDCellDat
 * \brief volume-based collision detection cell class.
 */
ZDEF_STRUCT( __ROKI_CLASS_EXPORT, rkCDCellDat ){
  zShape3D *shape;   /*!< shape to be checked */
  rkLink *link;      /*!< link which the shape belongs to */
  rkChain *chain;    /*!< chain which the shape belongs to */
  rkCDCellType type; /*!< stationary or movable shape */
  zBox3D bb;         /*!< bounding box in local frame */
  zAABox3D aabb;     /*!< axis aligned bounding box in the world frame */
  zBox3D obb;        /*!< oriented bounding box in the world frame */
  zPH3D ph;          /*!< polyhedron in the world frame */
  /* for a fake-crawler */
  bool slide_mode;
  double slide_vel;
  zVec3D slide_axis;
  /*! \cond */
  bool _bb_is_uptodate; /* check if bounding box is up-to-date */
  bool _ph_is_uptodate; /* check if polyhedron is up-to-date */
  bool _ph_is_closed;   /* check if polyhedron is closed and oriented outward */
  bool _ph_is_convex;   /* check if polyhedron is convex */
  /*! \endcond */
};
ZEDA_DEF_LIST_CLASS( rkCDCellList, rkCDCell, rkCDCellDat );

__BEGIN_DECLS

/*! \brief register collision detection cell.
 */
__ROKI_EXPORT rkCDCell *rkCDRegisterCell(rkCDCellList *clist, rkChain *chain, rkLink *link, zShape3D *shape, rkCDCellType type);

/*! \brief update the bounding box of a collision detection cell.
 */
__ROKI_EXPORT void rkCDCellUpdateBB(rkCDCell *cell);

/*! \brief update the polyhedron of a collision detection cell.
 */
__ROKI_EXPORT void rkCDCellUpdatePH(rkCDCell *cell);

/*! \brief update a collision detection cell.
 */
__ROKI_EXPORT void rkCDCellUpdate(rkCDCell *cell);

__END_DECLS

/*! \struct rkCDVertDat
 * \brief vertex-based collision detection cell class.
 */
ZDEF_STRUCT( __ROKI_CLASS_EXPORT, rkCDVertDat ){
  rkCDCell *cell;  /*!< collision detection cell */
  zVec3D *vert;    /*!< the vertex to be checked */
  zVec3D norm;     /*!< normal vector at the vertex */
  zVec3D axis[3];  /*!< z-x-y */
  zVec3D pro;      /*!< projection point of the vertex */
  zVec3D ref;      /*!< referential point to measure displacement of the vertex */
  /*! \cond */
  zVec3D _norm;    /* normal vector at the vertex in the link frame */
  zVec3D _axis[3]; /* axes of contact frame */
  zVec3D _pro;     /* projection point of the vertex in the link frame */
  zVec3D _ref;     /* referential point to measure displacement of the vertex in the link frame */
  zVec3D f;        /* contact force */
  rkContactFricType type; /* type to classify stick/slip mode */
  zVec3D dir;      /* direction of kinetic friction */
  zVec3D vel;      /* velocity of the vertex */
  /*! \endcond */
};
ZEDA_DEF_LIST_CLASS( rkCDVertList, rkCDVert, rkCDVertDat );

/*! \struct rkCDPlaneDat
 * \brief collision plane class.
 */
ZDEF_STRUCT( __ROKI_CLASS_EXPORT, rkCDPlaneDat ){
  zVec3D v;
  zVec3D norm;
  zVec2D r; /* pos on plane coordinate */
  zVec2D s; /* sliding direction */
};
ZEDA_DEF_LIST_CLASS( rkCDPlaneList, rkCDPlane, rkCDPlaneDat );

/*! \struct rkCDPairDat
 * \brief pair of collision class.
 */
ZDEF_STRUCT( __ROKI_CLASS_EXPORT, rkCDPairDat ){
  rkCDCell *cell[2];    /*!< a pair of collision detection cells */
  bool is_col;          /*!< flag to check collision */
  rkCDVertList vlist;   /*!< a list of vertices */
  zVec3D norm;          /*!< normal vector of the pair */
  zVec3D axis[3];       /*!< contact bases */
  zVec3D center;        /*!< center of collision volume */
  zPH3D colvol;         /*!< collision volume */
  rkCDPlaneList cplane; /*!< contact plane */
  rkContactInfo *ci;    /*!< contact information */
  zVec6D wrench;        /*!< contact wrench */
  zFrame3D ref[2];
  rkContactFricType type; /* type to classify stick/slip mode */
};
ZEDA_DEF_LIST_CLASS( rkCDPairList, rkCDPair, rkCDPairDat );

/*! \struct rkCD
 * \brief collision detector class.
 */
ZDEF_STRUCT( __ROKI_CLASS_EXPORT, rkCD ){
  rkCDCellList clist; /*!< a list of collision detection cells */
  rkCDPairList plist; /*!< a list of collision detection pairs */
  int colnum;         /*!< number of collision pairs */
  rkContactFricType def_type; /*!< default friction type */
};

__BEGIN_DECLS

__ROKI_EXPORT rkCD *rkCDCreate(rkCD *cd);
__ROKI_EXPORT void rkCDDestroy(rkCD *cd);
__ROKI_EXPORT void rkCDReset(rkCD *cd);
__ROKI_EXPORT void rkCDSetDefaultFricType(rkCD *cd, rkContactFricType type);

/*! \brief register a kinematic chain to a collision detector.
 *
 * rkCDRegisterChain() registers all shapes of a kinematic chain \a chain to a collision detector \a cd,
 * and registers pairs of them with those already registered.
 * In registering pairs, \a chain is temporarily set for the neutral posture, and a pair of shapes of
 * \a chain that are in collision at the posture is excluded from candidates of collision checking.
 * The posture of \a chain is restored after the registration.
 * \return
 * rkCDRegisterChain() returns a pointer \a cd if it succeeds. Otherwise, it returns the null pointer.
 */
__ROKI_EXPORT rkCD *rkCDRegisterChain(rkCD *cd, rkChain *chain, rkCDCellType type);
__ROKI_EXPORT void rkCDUnregisterChain(rkCD *cd, rkChain *chain);

__ROKI_EXPORT rkCD *rkCDRegisterPair(rkCD *cd, rkLink *link1, rkLink *link2);
__ROKI_EXPORT void rkCDUnregisterPair(rkCD *cd, rkLink *link1, rkLink *link2);
__ROKI_EXPORT void rkCDUnregisterPairChain(rkCD *cd, rkChain *chain);

__ROKI_EXPORT void rkCDPairPrint(rkCD *cd);
__ROKI_EXPORT void rkCDPairVertPrint(rkCD *cd);

/*! \brief check collisions of all pairs registered in a collision detector.
 *
 * rkCDColChkAABB(), rkCDColChkOBB() and rkCDColChkGJK() check if each pair of shapes registered in a
 * collision detector \a cd is in collision based on the axis-aligned bounding boxes, the oriented
 * bounding boxes, and the convex hulls of the shapes, respectively. The latter ones check only the
 * pairs that are in collision in the sense of the former ones.
 * rkCDColChkGJKOnly() checks all pairs based on the convex hulls without using the bounding boxes.
 *
 * rkCDColChkVert() finds vertices of each shape of a pair that are inside of the other shape, and
 * registers them to the pair. The normal vector at a vertex is directed outward from the other shape,
 * no matter if the vertex is inside or outside of it. A vertex exactly on the surface of the other
 * shape is not registered, since the normal vector is not determined.
 *
 * \a margin is a margin for the checking in length. Two shapes are regarded to be in collision if the
 * signed distance between them is less than \a margin. Namely, two shapes apart from each other by less
 * than \a margin are in collision if it is positive, and two shapes that penetrate each other by not
 * more than -\a margin are not in collision if it is negative. Two shapes only touching each other are
 * not in collision if it is zero.
 * The same criterion is applied to the vertices in rkCDColChkVert().
 *
 * The result for each pair is stored in is_col of the pair.
 * \return
 * rkCDColChkAABB(), rkCDColChkOBB() and rkCDColChkGJK() return the true value if at least one pair is
 * in collision. Otherwise, they return the false value.
 * rkCDColChkGJKOnly() and rkCDColChkVert() return no value.
 */
__ROKI_EXPORT bool rkCDColChkAABB(rkCD *cd, double margin);    /* AABB */
__ROKI_EXPORT bool rkCDColChkOBB(rkCD *cd, double margin);     /* AABB->OBB */
__ROKI_EXPORT bool rkCDColChkGJK(rkCD *cd, double margin);     /* AABB->OBB->GJK */
__ROKI_EXPORT void rkCDColChkVert(rkCD *cd, double margin);    /* AABB->OBB->Vert(PH) */

__ROKI_EXPORT void rkCDColChkGJKOnly(rkCD *cd, double margin); /* GJK */

__ROKI_EXPORT void rkCDColVol(rkCD *cd);         /* AABB->OBB->GJK->MP */
__ROKI_EXPORT void rkCDColVolDestroy(rkCD *cd);
__ROKI_EXPORT void rkCDColVolBREP(rkCD *cd);     /* AABB->OBB->BREP->CH */
__ROKI_EXPORT void rkCDColVolBREPFast(rkCD *cd); /* AABB->OBB->BREP->CH(Fast) */

__ROKI_EXPORT void rkCDColVolBREPVert(rkCD *cd); /* AABB->OBB->BREP->CH, Vert */

__ROKI_EXPORT void rkCDColVolCC3D(rkCD *cd);     /* AABB->OBB->GJK->CC3D */
__ROKI_EXPORT void rkCDColVolCC3DVert(rkCD *cd); /* AABB->OBB->GJK->CC3D, Vert */

/* for fd */
__ROKI_EXPORT ZEDA_DEF_LIST_QUICKSORT_PROTOTYPE( rkCDPlaneList, rkCDPlane );

__END_DECLS

#endif /* __RK_CD_H__ */
