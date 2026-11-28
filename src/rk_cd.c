/* RoKi - Robot Kinetics library
 * Copyright (C) 1998 Tomomichi Sugihara (Zhidao)
 *
 * rk_cd - collision detection
 * contributer: 2014-2015 Ken'ya Tanaka
 * contributer: 2014-2015 Naoki Wakisaka
 */

#include <roki/rk_cd.h>

/* initialize a collision detection cell. */
static void _rkCDCellInit(rkCDCell *cell)
{
  cell->data.shape = NULL;
  cell->data.link = NULL;
  cell->data.chain = NULL;
  cell->data.type = RK_CD_CELL_STAT;
  zAABox3DInit( &cell->data.aabb );
  zBox3DInit( &cell->data.obb );
  zPH3DInit( &cell->data.ph );
  cell->data._ph_is_closed = false;
  cell->data._ph_is_convex = false;
  cell->data._ph_is_obb = false;
}

/* create a collision detection cell. */
static rkCDCell *_rkCDCellCreate(rkCDCell *cell, rkChain *chain, rkLink *link, zShape3D *shape, rkCDCellType type)
{
  zVec3DData data;

  _rkCDCellInit( cell );
  cell->data.shape = shape;
  cell->data.link = link;
  cell->data.chain = chain;
  cell->data.type = type;
  cell->data._ph_is_uptodate = false;
  cell->data._bb_is_uptodate = false;
  /* for a fake-crawler */
  cell->data.slide_mode = false;
  cell->data.slide_vel = 0.0;
  /* convert the original shape to a polyhedron */
  if( !zShape3DToPH( cell->data.shape ) ) return NULL;
  /* create the bounding box of the shape */
  zVec3DDataAssignArray( &data, zPH3DVertArray(zShape3DPH(cell->data.shape)) );
  zVec3DDataOBB( &data, &cell->data.bb );
  zVec3DDataDestroy( &data );

  if( !zPH3DClone( zShape3DPH(cell->data.shape), &cell->data.ph ) ) return NULL;
  /* the closedness and the convexity are invariant under rigid motions, so that they are checked
   * only once here to choose the operations of the cell complex for the collision volume. */
  cell->data._ph_is_closed = zPH3DIsClosed( zShape3DPH(cell->data.shape) ) && zPH3DVolume( zShape3DPH(cell->data.shape) ) > 0;
  cell->data._ph_is_convex = cell->data._ph_is_closed && zPH3DIsConvex( zShape3DPH(cell->data.shape) );
  zPH3DXform( zShape3DPH(cell->data.shape), rkLinkWldFrame(cell->data.link), &cell->data.ph );

  zBox3DXform( &cell->data.bb, rkLinkWldFrame(cell->data.link), &cell->data.obb );
  zBox3DToAABox3D( &cell->data.obb, &cell->data.aabb );
  return cell;
}

/* destroy a collision detection cell. */
static void _rkCDCellDestroy(rkCDCell *cell)
{
  zPH3DDestroy( &cell->data.ph );
  _rkCDCellInit( cell );
}

/* register a collision detection cell. */
rkCDCell *rkCDCellReg(rkCDCellList *clist, rkChain *chain, rkLink *link, zShape3D *shape, rkCDCellType type)
{
  rkCDCell *cell;

  if( !( cell = zAlloc( rkCDCell, 1 ) ) ){
    ZALLOCERROR();
    return NULL;
  }
  if( !_rkCDCellCreate( cell, chain, link, shape, type ) ){
    _rkCDCellDestroy( cell );
    zFree( cell );
    return NULL;
  }
  zListInsertHead( clist, cell );
  return cell;
}

/* update bounding geometry regardless of the cell type or cache flags. */
static void _rkCDCellUpdateBB(rkCDCell *cell)
{
  zBox3DXform( &cell->data.bb, rkLinkWldFrame(cell->data.link), &cell->data.obb );
  zBox3DToAABox3D( &cell->data.obb, &cell->data.aabb );
  cell->data._bb_is_uptodate = true;
}

static void _rkCDCellUpdatePH(rkCDCell *cell)
{
  if( cell->data._ph_is_obb ){ /* restore the polyhedron replaced by the bounding box */
    zPH3DDestroy( &cell->data.ph );
    if( !zPH3DClone( zShape3DPH(cell->data.shape), &cell->data.ph ) ) return;
    cell->data._ph_is_obb = false;
  }
  zPH3DXform( zShape3DPH(cell->data.shape), rkLinkWldFrame(cell->data.link), &cell->data.ph );
  cell->data._ph_is_uptodate = true;
}

/* replace the polyhedron of a cell by its oriented bounding box. Once replaced, only the vertices are
 * updated, so that the addresses of the vertices referred from the list of vertices are kept. */
static bool _rkCDCellPHToOBB(rkCDCell *cell)
{
  int i;

  if( !cell->data._ph_is_obb ){
    zPH3DDestroy( &cell->data.ph );
    if( !zBox3DToPH( &cell->data.obb, &cell->data.ph ) ) return false;
    cell->data._ph_is_obb = true;
  } else{
    for( i=0; i<zPH3DVertNum(&cell->data.ph); i++ )
      zBox3DVert( &cell->data.obb, i, zPH3DVert(&cell->data.ph,i) );
    for( i=0; i<zPH3DFaceNum(&cell->data.ph); i++ )
      zTri3DCalcNorm( zPH3DFace(&cell->data.ph,i) );
  }
  cell->data._ph_is_uptodate = false;
  return true;
}

/* update the bounding box of a collision detection cell. */
void rkCDCellUpdateBB(rkCDCell *cell)
{
  if( cell->data.type == RK_CD_CELL_STAT || cell->data._bb_is_uptodate ) return;
  _rkCDCellUpdateBB( cell );
}

/* update the polyhedron of a collision detection cell. */
void rkCDCellUpdatePH(rkCDCell *cell)
{
  if( !cell->data._ph_is_obb &&
      ( cell->data.type == RK_CD_CELL_STAT || cell->data._ph_is_uptodate ) ) return;
  _rkCDCellUpdatePH( cell );
}

/* update a collision detection cell. */
void rkCDCellUpdate(rkCDCell *cell)
{
  rkCDCellUpdateBB( cell );
  rkCDCellUpdatePH( cell );
}

/* create a collision detector. */
rkCD *rkCDCreate(rkCD *cd)
{
  zListInit( &cd->clist );
  zListInit( &cd->plist );
  cd->colnum = 0;
  cd->def_type = RK_CONTACT_KF;
  return cd;
}

/* destroy a pair of collision detection cells. */
static void _rkCDPairDestroy(rkCDPair *pair)
{
  zListDestroy( rkCDVert, &pair->data.vlist );
  zListDestroy( rkCDPlane, &pair->data.cplane );
  zPH3DDestroy( &pair->data.colvol );
}

/* destroy a collision detector. */
void rkCDDestroy(rkCD *cd)
{
  rkCDCell *cp;
  rkCDPair *pair;

  while( !zListIsEmpty( &cd->clist ) ){
    zListDeleteHead( &cd->clist, &cp );
    _rkCDCellDestroy( cp );
    zFree( cp );
  }
  while( !zListIsEmpty( &cd->plist ) ){
    zListDeleteHead( &cd->plist, &pair );
    _rkCDPairDestroy( pair );
    zFree( pair );
  }
}

/* register a pair of collision detection cells. */
static rkCDPair *_rkCDPairReg(rkCD *cd, rkCDCell *c1, rkCDCell *c2)
{
  rkCDPair *pair;

  if( !( pair = zAlloc( rkCDPair, 1 ) ) ){
    ZALLOCERROR();
    return NULL;
  }
  pair->data.cell[0] = c1;
  pair->data.cell[1] = c2;
  pair->data.is_col = false;
  zListInit( &pair->data.vlist );
  zListInit( &pair->data.cplane );
  zListInsertHead( &cd->plist, pair );
  zPH3DInit( &pair->data.colvol );
  return pair;
}

/* register all pairs of collision detection cells. */
static rkCD *_rkCDPairCellReg(rkCD *cd, rkCDCell *cell)
{
  rkCDCell *cp;
  zVec3D v1, v2;

  zListForEach( &cd->clist, cp ){
    if( cp->data.type == RK_CD_CELL_STAT && cell->data.type == RK_CD_CELL_STAT )
      continue;
    if( cp->data.link == cell->data.link )
      continue;
    /* ignore a pair in permanent collision */
    if( cp->data.chain ==  cell->data.chain )
      if( zColChkAABox3D( &cp->data.aabb, &cell->data.aabb, 0 ) )
        if( zColChkBox3D( &cp->data.obb, &cell->data.obb, 0 ) )
          if( zColChkPH3D( &cp->data.ph, &cell->data.ph, zTOL, &v1, &v2 ) )
            continue;
    if( !_rkCDPairReg( cd, cp, cell ) ) break;
  }
  return cd;
}

/* reset a collision detector. */
void rkCDReset(rkCD *cd)
{
  rkCDPair *pair;
  rkCDCell *cell;

  zListForEach( &cd->plist, pair ){
    pair->data.is_col = false;
    zListDestroy( rkCDPlane, &pair->data.cplane );
  }
  zListForEach( &cd->clist, cell ){
    cell->data._ph_is_uptodate = false;
    cell->data._bb_is_uptodate = false;
  }
}

void rkCDSetDefaultFricType(rkCD *cd, rkContactFricType type)
{
  cd->def_type = type;
}

/* register a pair of links in a collision detector. */
rkCD *rkCDPairReg(rkCD *cd, rkLink *link1, rkLink *link2)
{
  rkCDCell *cp0, *cp1;
  rkCDPair *pair;

  zListForEach( &cd->plist, pair )
    if( ( pair->data.cell[0]->data.link == link1 && pair->data.cell[1]->data.link == link2 ) ||
        ( pair->data.cell[0]->data.link == link2 && pair->data.cell[1]->data.link == link1 ) )
      return cd;
  zListForEach( &cd->clist, cp0 )
    for( cp1=zListCellNext(cp0); cp1!=zListRoot(&cd->clist); cp1=zListCellNext(cp1) )
      if( ( cp0->data.link == link1 && cp1->data.link == link2 ) ||
          ( cp0->data.link == link2 && cp1->data.link == link1 ) )
        _rkCDPairReg( cd, cp0, cp1 );
  return cd;
}

/* unregister a pair of links from a collision detector. */
void rkCDPairUnreg(rkCD *cd, rkLink *link1, rkLink *link2)
{
  rkCDPair *cp, *temp;

  if( zListIsEmpty( &cd->plist ) ) return;
  zListForEach( &cd->plist, cp ){
    if( ( cp->data.cell[0]->data.link == link1 && cp->data.cell[1]->data.link == link2 ) ||
        ( cp->data.cell[0]->data.link == link2 && cp->data.cell[1]->data.link == link1 ) ){
      temp = zListCellPrev(cp);
      _rkCDPairDestroy( cp );
      zListPurge( &cd->plist, cp );
      zFree( cp );
      cp = temp;
    }
  }
}

void rkCDPairChainUnreg(rkCD *cd, rkChain *chain)
{
  rkCDPair *cp, *temp;

  if( zListIsEmpty( &cd->plist ) ) return;
  zListForEach( &cd->plist, cp ){
    if( ( cp->data.cell[0]->data.chain == chain && cp->data.cell[1]->data.chain == chain ) ){
      temp = zListCellPrev(cp);
      _rkCDPairDestroy( cp );
      zListPurge( &cd->plist, cp );
      zFree( cp );
      cp = temp;
    }
  }
}

void rkCDPairPrint(rkCD *cd)
{
  rkCDPair *cp;
  int i = 0;

  printf( "number : flag : chain1 link1 shape1 : chain2 link2 shape2\n" );
  zListForEach( &cd->plist, cp ){
    printf( "%d : %s : %s %s %s : %s %s %s\n", i,
      zBoolStr(cp->data.is_col),
      zName(cp->data.cell[0]->data.chain), zName(cp->data.cell[0]->data.link), zName(cp->data.cell[0]->data.shape),
      zName(cp->data.cell[1]->data.chain), zName(cp->data.cell[1]->data.link), zName(cp->data.cell[1]->data.shape) );
    i++;
  }
}

#define __vec_label_print(label,v) \
  printf( "%s %g %g %g", label, (v)->e[zX], (v)->e[zY], (v)->e[zZ] )

void rkCDPairVertPrint(rkCD *cd)
{
  rkCDPair *cp;
  rkCDVert *v;
  int i = 0;

  printf( "number : flag : chain1 shape1 : chain2 shape2\n" );
  zListForEach( &cd->plist, cp ){
    printf( "%d : %s : %s %s : %s %s\n", i,
      zBoolStr(cp->data.is_col),
      zName(cp->data.cell[0]->data.chain), zName(cp->data.cell[0]->data.shape),
      zName(cp->data.cell[1]->data.chain), zName(cp->data.cell[1]->data.shape) );
    zListForEach( &cp->data.vlist, v ){
      printf( "%s %s", zName(v->data.cell->data.chain), zName(v->data.cell->data.link) );
      __vec_label_print( " vert", v->data.vert );
      __vec_label_print( " norm", &v->data.norm );
      __vec_label_print( " pro",  &v->data.pro );
      __vec_label_print( " ref",  &v->data.ref );
      printf( "\n" );
    }
    i++;
  }
}

#undef __vec_label_print

/* register cells and pairs in the current chain configuration. */
static rkCD *_rkCDChainReg(rkCD *cd, rkChain *chain, rkCDCellType type)
{
  zShape3DListCell *sc;
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    zListForEach( &rkChainLink(chain,i)->body.shapelist, sc ){
      if( !rkCDCellReg( &cd->clist, chain, rkChainLink(chain,i), sc->data, type ) )
        return NULL;
      if( zListSize(&cd->clist) > 1 )
        _rkCDPairCellReg( cd, zListHead(&cd->clist) );
    }
  return cd;
}

/* register a chain to a collision detector. */
rkCD *rkCDChainReg(rkCD *cd, rkChain *chain, rkCDCellType type)
{
  rkCDCell *cell;
  rkCD *ret;
  zVec joint_dis;
  int joint_size;

  if( ( joint_size = rkChainJointSize( chain ) ) == 0 )
    return _rkCDChainReg( cd, chain, type );
  if( !( joint_dis = zVecAlloc( joint_size ) ) ) return NULL;
  rkChainGetJointDisAll( chain, joint_dis );
  /* Exclude self-collisions in the neutral pose. */
  rkChainNeutralize( chain );
  ret = _rkCDChainReg( cd, chain, type );
  /* Restore the pose even on failure. */
  rkChainSetJointDisAll( chain, joint_dis );
  rkChainUpdateFK( chain );
  zVecFree( joint_dis );
  /* Refresh static cells too. */
  zListForEach( &cd->clist, cell ){
    if( cell->data.chain != chain ) continue;
    _rkCDCellUpdateBB( cell );
    _rkCDCellUpdatePH( cell );
  }
  return ret;
}

void rkCDChainUnreg(rkCD *cd, rkChain *chain)
{
  rkCDPair *pair, *ptemp;
  rkCDCell *cell, *ctemp;

  zListForEach( &cd->plist, pair ){
    if( ( pair->data.cell[0]->data.chain == chain ) || ( pair->data.cell[1]->data.chain == chain ) ){
      ptemp = zListCellPrev(pair);
      _rkCDPairDestroy( pair );
      zListPurge( &cd->plist, pair );
      zFree( pair );
      pair = ptemp;
    }
  }
  zListForEach( &cd->clist, cell ){
    if( cell->data.chain == chain ){
      ctemp = zListCellPrev(cell);
      _rkCDCellDestroy( cell );
      zListPurge( &cd->clist, cell );
      zFree( cell );
      cell = ctemp;
    }
  }
}

static bool _rkCDColChkAABB(rkCD *cd)
{
  bool is_col;
  rkCDPair *cp;

  is_col = false;
  zListForEach( &cd->plist, cp ){
    rkCDCellUpdateBB( cp->data.cell[0] );
    rkCDCellUpdateBB( cp->data.cell[1] );
    if( zColChkAABox3D( &cp->data.cell[0]->data.aabb, &cp->data.cell[1]->data.aabb, 0 ) ){
      cp->data.is_col = true;
      is_col = true;
    }
  }
  return is_col;
}

static bool _rkCDColChkOBB(rkCD *cd)
{
  bool is_col;
  rkCDPair *cp;

  is_col = false;
  zListForEach( &cd->plist, cp ){
    if( cp->data.is_col ){
      if( !zColChkBox3D( &cp->data.cell[0]->data.obb, &cp->data.cell[1]->data.obb, 0 ) )
        cp->data.is_col = false;
      else
        is_col = true;
    }
  }
  return is_col;
}

static bool _rkCDColChkGJK(rkCD *cd)
{
  bool is_col;
  rkCDPair *cp;
  zVec3D v1, v2;

  is_col = false;
  zListForEach( &cd->plist, cp ){
    if( cp->data.is_col ){
      rkCDCellUpdatePH( cp->data.cell[0] );
      rkCDCellUpdatePH( cp->data.cell[1] );
      if( !zColChkPH3D( &cp->data.cell[0]->data.ph, &cp->data.cell[1]->data.ph, zTOL, &v1, &v2 ) )
        cp->data.is_col = false;
      else{
        is_col = true;
      }
    }
  }
  return is_col;
}

bool rkCDColChkAABB(rkCD *cd)
{
  if( zListIsEmpty( &cd->plist ) ) return false;
  rkCDReset( cd );
  return _rkCDColChkAABB( cd );
}

bool rkCDColChkOBB(rkCD *cd)
{
  return rkCDColChkAABB( cd ) ? _rkCDColChkOBB( cd ) : false;
}

bool rkCDColChkGJK(rkCD *cd)
{
  return rkCDColChkOBB( cd ) ? _rkCDColChkGJK( cd ) : false;
}

void rkCDColChkGJKOnly(rkCD *cd)
{
  rkCDPair *cp;
  zVec3D v1, v2;

  if( zListIsEmpty( &cd->plist ) ) return;
  rkCDReset( cd );
  zListForEach( &cd->plist, cp ){
    rkCDCellUpdatePH( cp->data.cell[0] );
    rkCDCellUpdatePH( cp->data.cell[1] );
    if( zColChkPH3D( &cp->data.cell[0]->data.ph, &cp->data.cell[1]->data.ph, zTOL, &v1, &v2 ) )
      cp->data.is_col = true;
  }
}

/* the closest point on the boundary of a polyhedron to a point. Note that zPH3DClosest() returns the
 * point itself if it is inside of the polyhedron. */
static void _rkCDPH3DBoundaryClosest(zPH3D *ph, zVec3D *point, zVec3D *cp)
{
  zVec3D ncp;
  double d, dmin = HUGE_VAL;
  int i;

  zVec3DCopy( point, cp );
  for( i=0; i<zPH3DFaceNum(ph); i++ )
    if( ( d = zTri3DClosest( zPH3DFace(ph,i), point, &ncp ) ) < dmin ){
      zVec3DCopy( &ncp, cp );
      dmin = d;
    }
}

static bool _rkCDVertNorm(zPH3D *ph, zVec3D *vert, zVec3D *norm, zVec3D *pro)
{
  _rkCDPH3DBoundaryClosest( ph, vert, pro );
  _zVec3DSub( pro, vert, norm );
  if( zVec3DIsTiny( norm ) ) return false;
  zVec3DNormalizeNCDRC( norm );
  return true;
}

static rkCDVert *_rkCDVertReg(rkCD *cd, rkCDPair *pair, rkCDVertList *vlist, rkCDCell *cell0, int v_id)
{
  rkCDVert *v, *cp;
  zVec3D pro, sub, vert;
  bool flag = false;
  rkCDCell *cell1;

  if( !( v = zAlloc( rkCDVert, 1 ) ) ){
    ZALLOCERROR();
    return NULL;
  }
  cell1 = pair->data.cell[ pair->data.cell[0] == cell0 ? 1 : 0 ];
  v->data.cell = cell0;
  v->data.vert = zPH3DVert(&cell0->data.ph,v_id);

  zListForEach( &pair->data.vlist, cp )
    if( cp->data.vert == zPH3DVert(&cell0->data.ph,v_id) ){
      zVec3DCopy( &cp->data._ref, &v->data._ref );
      zVec3DCopy( &cp->data._norm, &v->data._norm );
      zVec3DCopy( &cp->data._axis[0], &v->data._axis[0] );
      zVec3DCopy( &cp->data._axis[1], &v->data._axis[1] );
      zVec3DCopy( &cp->data._axis[2], &v->data._axis[2] );
      zXform3DInv( rkLinkWldFrame(cell1->data.link), zPH3DVert(&cell0->data.ph, v_id), &vert );
      zVec3DSub( &cp->data._pro, &vert, &sub );
      zVec3DProj( &sub, &v->data._norm, &pro );
      zVec3DAdd( &vert, &pro, &v->data._pro );
      zMulMat3DVec3D( rkLinkWldAtt(cell1->data.link), &v->data._norm, &v->data.norm );
      zXform3D( rkLinkWldFrame(cell1->data.link), &v->data._pro, &v->data.pro );
      zXform3D( rkLinkWldFrame(cell1->data.link), &v->data._ref, &v->data.ref );
      zMulMat3DVec3D( rkLinkWldAtt(cell1->data.link), &v->data._axis[0], &v->data.axis[0] );
      zMulMat3DVec3D( rkLinkWldAtt(cell1->data.link), &v->data._axis[1], &v->data.axis[1] );
      zMulMat3DVec3D( rkLinkWldAtt(cell1->data.link), &v->data._axis[2], &v->data.axis[2] );
      v->data.type = cp->data.type;
      flag = true;
    }
  if( zListIsEmpty( &pair->data.vlist ) || !flag ){
    if( !_rkCDVertNorm( &cell1->data.ph, zPH3DVert(&cell0->data.ph, v_id), &v->data.norm, &v->data.pro ) ){
      zFree( v );
      return NULL;
    }
    zVec3DCopy( &v->data.pro, &v->data.ref );
    zVec3DCopy( &v->data.norm, &v->data.axis[0] );
    zVec3DOrthoSpace( &v->data.axis[0], &v->data.axis[1], &v->data.axis[2] );
    zMulMat3DTVec3D( rkLinkWldAtt(cell1->data.link), &v->data.norm, &v->data._norm );
    zXform3DInv( rkLinkWldFrame(cell1->data.link), &v->data.pro, &v->data._pro );
    zXform3DInv( rkLinkWldFrame(cell1->data.link), &v->data.ref, &v->data._ref );
    zMulMat3DTVec3D( rkLinkWldAtt(cell1->data.link), &v->data.axis[0], &v->data._axis[0] );
    zMulMat3DTVec3D( rkLinkWldAtt(cell1->data.link), &v->data.axis[1], &v->data._axis[1] );
    zMulMat3DTVec3D( rkLinkWldAtt(cell1->data.link), &v->data.axis[2], &v->data._axis[2] );
    v->data.type = cd->def_type;
  }
  zListInsertHead( vlist, v );
  return v;
}

static int _rkCDPairColChkVert(rkCD *cd, rkCDPair *cp)
{
  rkCDVertList temp;
  int i, ret = 0;

  zListInit( &temp );
  for( i=0; i<zPH3DVertNum(&cp->data.cell[0]->data.ph); i++ )
    if( zPH3DPointIsInside( &cp->data.cell[1]->data.ph, zPH3DVert(&cp->data.cell[0]->data.ph,i), 0 ) ){
      if( _rkCDVertReg( cd, cp, &temp, cp->data.cell[0], i ) )
        ret++;
    }
  for( i=0; i<zPH3DVertNum(&cp->data.cell[1]->data.ph); i++ )
    if( zPH3DPointIsInside( &cp->data.cell[0]->data.ph, zPH3DVert(&cp->data.cell[1]->data.ph,i), 0 ) ){
      if( _rkCDVertReg( cd, cp, &temp, cp->data.cell[1], i ) )
        ret++;
    }
  zListDestroy( rkCDVert, &cp->data.vlist );
  zListMove( &temp, &cp->data.vlist );
  if( zListIsEmpty( &cp->data.vlist ) )
    cp->data.is_col = false;
  return ret;
}

static void _rkCDColChkVert(rkCD *cd)
{
  rkCDPair *cp;

  cd->colnum = 0;
  zListForEach( &cd->plist, cp ){
    if( cp->data.is_col ){
      rkCDCellUpdatePH( cp->data.cell[0] );
      rkCDCellUpdatePH( cp->data.cell[1] );
      cd->colnum += _rkCDPairColChkVert( cd, cp );
    } else{
      if( !zListIsEmpty( &cp->data.vlist ) )
        zListDestroy( rkCDVert, &cp->data.vlist );
    }
  }
}

void rkCDColChkVert(rkCD *cd)
{
  rkCDColChkOBB( cd );
  _rkCDColChkVert( cd );
}

static void _rkCDColChkOBBVert(rkCD *cd)
{
  rkCDPair *cp;
  rkCDVertList temp;
  int i;

  cd->colnum = 0;
  zListForEach( &cd->plist, cp ){
    if( cp->data.is_col ){
      if( !_rkCDCellPHToOBB( cp->data.cell[0] ) || !_rkCDCellPHToOBB( cp->data.cell[1] ) ){
        zListDestroy( rkCDVert, &cp->data.vlist );
        cp->data.is_col = false;
        continue;
      }
      zListInit( &temp );
      for( i=0; i<zPH3DVertNum(&cp->data.cell[0]->data.ph); i++ )
        if( zPH3DPointIsInside( &cp->data.cell[1]->data.ph, zPH3DVert(&cp->data.cell[0]->data.ph,i), 0 ) &&
            _rkCDVertReg( cd, cp, &temp, cp->data.cell[0], i ) )
          cd->colnum++;
      for( i=0; i<zPH3DVertNum(&cp->data.cell[1]->data.ph); i++ )
        if( zPH3DPointIsInside( &cp->data.cell[0]->data.ph, zPH3DVert(&cp->data.cell[1]->data.ph,i), 0 ) &&
            _rkCDVertReg( cd, cp, &temp, cp->data.cell[1], i ) )
          cd->colnum++;
      zListDestroy( rkCDVert, &cp->data.vlist );
      zListMove( &temp, &cp->data.vlist );
      if( zListIsEmpty( &cp->data.vlist ) )
        cp->data.is_col = false;
    } else{
      if( !zListIsEmpty( &cp->data.vlist ) )
        zListDestroy( rkCDVert, &cp->data.vlist );
    }
  }
}

void rkCDColChkOBBVert(rkCD *cd)
{
  rkCDColChkOBB( cd );
  _rkCDColChkOBBVert( cd );
}

/* normal vector of a collision volume, which is the area vector of the faces of the volume lying on
 * the boundary of the second polyhedron ph1, namely, of the surface of ph1 inside of the first one.
 * Since the volume is closed, it is opposite to the area vector of the faces lying on the first one. */
static zVec3D *_rkCDColVolNorm(zPH3D *colvol, zPH3D *ph1, zVec3D *center, zVec3D *norm)
{
  zTri3D *f, *g;
  zVec3D c, d;
  double tol = 0;
  int i, j;

  for( i=0; i<zPH3DVertNum(colvol); i++ )
    tol = zMax( tol, zVec3DSqrDist( zPH3DVert(colvol,i), center ) );
  tol = 1.0e-6 * sqrt( tol ); /* tolerance relative to the size of the volume */
  zVec3DZero( norm );
  for( i=0; i<zPH3DFaceNum(colvol); i++ ){
    f = zPH3DFace(colvol,i);
    zTri3DBarycenter( f, &c );
    for( j=0; j<zPH3DFaceNum(ph1); j++ ){
      g = zPH3DFace(ph1,j);
      if( zVec3DInnerProd( zTri3DNorm(f), zTri3DNorm(g) ) < 1.0 - 1.0e-6 ) continue;
      zVec3DSub( &c, zTri3DVert(g,0), &d );
      if( fabs( zVec3DInnerProd( &d, zTri3DNorm(g) ) ) > tol ) continue;
      zVec3DCatDRC( norm, zTri3DArea(f), zTri3DNorm(f) );
      break;
    }
  }
  if( zVec3DIsTiny( norm ) ) /* the second polyhedron is not inside of the first one */
    zVec3DCopy( ZVEC3DZ, norm );
  else
    zVec3DNormalizeNCDRC( norm );
  return norm;
}

static void _rkCDColVol(rkCD *cd)
{
  rkCDPair *cp;

  cd->colnum = 0;
  zListForEach( &cd->plist, cp )
    if( cp->data.is_col ){
      rkCDCellUpdatePH( cp->data.cell[0] );
      rkCDCellUpdatePH( cp->data.cell[1] );
      zPH3DDestroy( &cp->data.colvol );
      if( !zIntersectPH3D( &cp->data.cell[0]->data.ph, &cp->data.cell[1]->data.ph, &cp->data.colvol ) )
        cp->data.is_col = false;
      else{
        cd->colnum++;
        /* center */
        zPH3DBarycenter( &cp->data.colvol, &cp->data.center );
        /* axis */
        _rkCDColVolNorm( &cp->data.colvol, &cp->data.cell[1]->data.ph, &cp->data.center, &cp->data.norm );
        zVec3DCopy( &cp->data.norm, &cp->data.axis[0] );
        zVec3DOrthoSpace( &cp->data.axis[0], &cp->data.axis[1], &cp->data.axis[2] );
      }
    }
}

void rkCDColVol(rkCD *cd)
{
  rkCDColChkOBB( cd );
  _rkCDColVol( cd );
}

void rkCDColVolDestroy(rkCD *cd)
{
  rkCDPair *cp;

  zListForEach( &cd->plist, cp )
    zPH3DDestroy( &cp->data.colvol );
}

static void _rkCDIntegrationNormBREP(zBREP *b1, zBREP *b2, zVec3D *norm)
{
  zVec3D v, v1, v2;
  zBREPFaceListCell *fc;

  zVec3DZero( norm );
  zListForEach( &b1->flist, fc ){
    zVec3DSub( &fc->data.v[1]->data.p, &fc->data.v[0]->data.p, &v1 );
    zVec3DSub( &fc->data.v[2]->data.p, &fc->data.v[0]->data.p, &v2 );
    zVec3DOuterProd( &v1, &v2, &v );
    zVec3DSubDRC( norm, &v );
  }
  zListForEach( &b2->flist, fc ){
    zVec3DSub( &fc->data.v[1]->data.p, &fc->data.v[0]->data.p, &v1 );
    zVec3DSub( &fc->data.v[2]->data.p, &fc->data.v[0]->data.p, &v2 );
    zVec3DOuterProd( &v1, &v2, &v );
    zVec3DAddDRC( norm, &v );
  }
  if( zVec3DIsTiny( norm ) ){
    zVec3DCopy( ZVEC3DZ, norm );
  } else{
    zVec3DNormalizeNCDRC( norm );
  }
}

static zPH3D *_rkCDBREPMergeCH(zBREP *b1, zBREP *b2, zPH3D *ph)
{
  zBREPVertListCell *vc;
  zVec3DData data;

  zVec3DDataInitAddrList( &data );
  zListForEach( &b1->vlist, vc )
    zVec3DDataAdd( &data, &vc->data.p );
  zListForEach( &b2->vlist, vc )
    zVec3DDataAdd( &data, &vc->data.p );
  zVec3DDataConvexHull( &data, ph );
  zVec3DDataDestroy( &data );
  return ph;
}

static bool _rkCDColVolError(zPH3D *ph)
{
  int i, j, v[3];

  for( i=0; i<zPH3DFaceNum(ph); i++ ){
    for( j=0; j<3; j++ )
      v[j] = (int)( zPH3DFaceVert(ph,i,j)-zPH3DVertBuf(ph) );
    if( v[0] < 0 || v[0] > zPH3DVertNum(ph) ||
        v[1] < 0 || v[1] > zPH3DVertNum(ph) ||
        v[2] < 0 || v[2] > zPH3DVertNum(ph)){
      return true;
    }
  }
  return false;
}

/* initialize a B-Rep solid, so that it can be destroyed even if it is not created. */
static void _rkCDBREPInit(zBREP *brep)
{
  zListInit( &brep->vlist );
  zListInit( &brep->elist );
  zListInit( &brep->flist );
}

static int _rkCDPairColVolBREP(rkCDPair *cp)
{
  zBREP brep[2];
  int ret = 0;

  _rkCDBREPInit( &brep[0] );
  _rkCDBREPInit( &brep[1] );
  zPH3DDestroy( &cp->data.colvol );
  if( !zPH3D2BREP( &cp->data.cell[0]->data.ph, &brep[0] ) ||
      !zPH3D2BREP( &cp->data.cell[1]->data.ph, &brep[1] ) ||
      !zBREPTruncPH3D( &brep[0], &cp->data.cell[1]->data.ph ) ||
      !zBREPTruncPH3D( &brep[1], &cp->data.cell[0]->data.ph ) ||
      ( zListIsEmpty(&brep[0].vlist) && zListIsEmpty(&brep[1].vlist) ) ){
    cp->data.is_col = false;
    goto CONTINUE;
  }
  ret++;
  /* norm */
  _rkCDIntegrationNormBREP( &brep[0], &brep[1], &cp->data.norm );
  /* merge */
  _rkCDBREPMergeCH( &brep[0], &brep[1], &cp->data.colvol );
  /* safety */
  if( zPH3DVertNum(&cp->data.colvol) < 4 || zPH3DFaceNum(&cp->data.colvol) < 4 ||
      _rkCDColVolError( &cp->data.colvol ) ){
    cp->data.is_col = false;
    ret--;
    zPH3DDestroy( &cp->data.colvol );
    goto CONTINUE;
  }
  /* axis */
  zVec3DCopy( &cp->data.norm, &cp->data.axis[0] );
  zVec3DOrthoSpace( &cp->data.axis[0], &cp->data.axis[1], &cp->data.axis[2] );
  /* center */
  zPH3DBarycenter( &cp->data.colvol, &cp->data.center );
 CONTINUE:
  zBREPDestroy( &brep[0] );
  zBREPDestroy( &brep[1] );
  return ret;
}

static void _rkCDColVolBREP(rkCD *cd)
{
  rkCDPair *cp;

  cd->colnum = 0;
  zListForEach( &cd->plist, cp )
    if( cp->data.is_col ){
      rkCDCellUpdatePH( cp->data.cell[0] );
      rkCDCellUpdatePH( cp->data.cell[1] );
      cd->colnum += _rkCDPairColVolBREP( cp );
    }
}

static void _rkCDColVolBREPFast(rkCD *cd)
{
  rkCDPair *cp;
  zBREP brep[2];
  zAABox3D ib;

  cd->colnum = 0;
  zListForEach( &cd->plist, cp )
    if( cp->data.is_col ){
      rkCDCellUpdatePH( cp->data.cell[0] );
      rkCDCellUpdatePH( cp->data.cell[1] );
      _rkCDBREPInit( &brep[0] );
      _rkCDBREPInit( &brep[1] );
      zPH3DDestroy( &cp->data.colvol );
      if( !zIntersectPH3DBox( &cp->data.cell[0]->data.ph, &cp->data.cell[1]->data.ph, &ib ) ||
          !zPH3D2BREPInBox( &cp->data.cell[0]->data.ph, &ib, &brep[0] ) ||
          !zPH3D2BREPInBox( &cp->data.cell[1]->data.ph, &ib, &brep[1] ) ||
          !zBREPTruncPH3D( &brep[0], &cp->data.cell[1]->data.ph ) ||
          !zBREPTruncPH3D( &brep[1], &cp->data.cell[0]->data.ph ) ||
          ( zListIsEmpty(&brep[0].vlist) && zListIsEmpty(&brep[1].vlist) ) ){
        cp->data.is_col = false;
        goto CONTINUE;
      }
      cd->colnum++;
      /* norm */
      _rkCDIntegrationNormBREP( &brep[0], &brep[1], &cp->data.norm );
      /* merge */
      _rkCDBREPMergeCH( &brep[0], &brep[1], &cp->data.colvol );
      /* axis */
      zVec3DCopy( &cp->data.norm, &cp->data.axis[0] );
      zVec3DOrthoSpace( &cp->data.axis[0], &cp->data.axis[1], &cp->data.axis[2] );
      /* center */
      zPH3DBarycenter( &cp->data.colvol, &cp->data.center );
     CONTINUE:
      zBREPDestroy( &brep[0] );
      zBREPDestroy( &brep[1] );
    }
}

void rkCDColVolBREP(rkCD *cd)
{
  rkCDColChkOBB( cd );
  _rkCDColVolBREP( cd );
}

void rkCDColVolBREPFast(rkCD *cd)
{
  rkCDColChkOBB( cd );
  _rkCDColVolBREPFast( cd );
}

static void _rkCDColVolBREPVert(rkCD *cd)
{
  rkCDPair *cp;

  cd->colnum = 0;
  zListForEach( &cd->plist, cp ){
    if( cp->data.is_col ){
      rkCDCellUpdatePH( cp->data.cell[0] );
      rkCDCellUpdatePH( cp->data.cell[1] );
      if( cp->data.ci && rkContactInfoType(cp->data.ci) == RK_CONTACT_RIGID )
        cd->colnum += _rkCDPairColVolBREP( cp );
      else
        cd->colnum += _rkCDPairColChkVert( cd, cp );
    } else {
      if( !zListIsEmpty( &cp->data.vlist ) )
        zListDestroy( rkCDVert, &cp->data.vlist );
    }
  }
}

void rkCDColVolBREPVert(rkCD *cd)
{
  rkCDColChkOBB( cd );
  _rkCDColVolBREPVert( cd );
}

/* collision volume of a pair based on the 3D cell complex. The solid starts from the intersection
 * of the bounding boxes of the cells slightly enlarged, so that only the faces of the cells near the
 * collision volume are processed, and is intersected with the cells one after the other. */
static int _rkCDPairColVolCC3D(rkCDPair *cp)
{
  rkCDCell *cell0, *cell1;
  zCC3D cc;
  zAABox3D ib;
  double d;
  int k, ret = 0;

  cell0 = cp->data.cell[0];
  cell1 = cp->data.cell[1];
  zPH3DDestroy( &cp->data.colvol );
  zCC3DInit( &cc );
  if( !cell0->data._ph_is_closed || !cell1->data._ph_is_closed ||
      !zIntersectPH3DBox( &cell0->data.ph, &cell1->data.ph, &ib ) ) goto TERMINATE;
  d = zMax3( ib.max.c.x - ib.min.c.x, ib.max.c.y - ib.min.c.y, ib.max.c.z - ib.min.c.z );
  for( k=0; k<3; k++ ){
    ib.min.e[k] -= 1.0e-3 * d;
    ib.max.e[k] += 1.0e-3 * d;
  }
  if( !zCC3DFromAABox3D( &cc, &ib ) ||
      !( cell0->data._ph_is_convex ? zCC3DIntersectConvex( &cc, &cell0->data.ph ) : zCC3DIntersectNonconvex( &cc, &cell0->data.ph ) ) ||
      !( cell1->data._ph_is_convex ? zCC3DIntersectConvex( &cc, &cell1->data.ph ) : zCC3DIntersectNonconvex( &cc, &cell1->data.ph ) ) ||
      !zCC3DToPH3D( &cc, &cp->data.colvol ) ) goto TERMINATE;
  /* safety */
  if( zPH3DVertNum(&cp->data.colvol) < 4 || zPH3DFaceNum(&cp->data.colvol) < 4 ){
    zPH3DDestroy( &cp->data.colvol );
    goto TERMINATE;
  }
  ret++;
  /* norm: the area normal vector of the surface of cell1 inside of cell0, which is equal to that of
   * the surface of cell0 inside of cell1 with the opposite sign, since the boundary is closed. */
  if( !zCC3DAreaNormalVec( &cc, &cp->data.norm ) || zVec3DIsTiny( &cp->data.norm ) )
    zVec3DCopy( ZVEC3DZ, &cp->data.norm ); /* cell1 is not inside of cell0 */
  else
    zVec3DNormalizeNCDRC( &cp->data.norm );
  /* axis */
  zVec3DCopy( &cp->data.norm, &cp->data.axis[0] );
  zVec3DOrthoSpace( &cp->data.axis[0], &cp->data.axis[1], &cp->data.axis[2] );
  /* center */
  zCC3DBarycenter( &cc, &cp->data.center );
 TERMINATE:
  if( ret == 0 ) cp->data.is_col = false;
  zCC3DDestroy( &cc );
  return ret;
}

static void _rkCDColVolCC3D(rkCD *cd)
{
  rkCDPair *cp;

  cd->colnum = 0;
  zListForEach( &cd->plist, cp )
    if( cp->data.is_col ){
      rkCDCellUpdatePH( cp->data.cell[0] );
      rkCDCellUpdatePH( cp->data.cell[1] );
      cd->colnum += _rkCDPairColVolCC3D( cp );
    }
}

void rkCDColVolCC3D(rkCD *cd)
{
  rkCDColChkGJK( cd );
  _rkCDColVolCC3D( cd );
}

static void _rkCDColVolCC3DVert(rkCD *cd)
{
  rkCDPair *cp;

  cd->colnum = 0;
  zListForEach( &cd->plist, cp ){
    if( cp->data.is_col ){
      rkCDCellUpdatePH( cp->data.cell[0] );
      rkCDCellUpdatePH( cp->data.cell[1] );
      if( cp->data.ci && rkContactInfoType(cp->data.ci) == RK_CONTACT_RIGID )
        cd->colnum += _rkCDPairColVolCC3D( cp );
      else
        cd->colnum += _rkCDPairColChkVert( cd, cp );
    } else {
      if( !zListIsEmpty( &cp->data.vlist ) )
        zListDestroy( rkCDVert, &cp->data.vlist );
    }
  }
}

void rkCDColVolCC3DVert(rkCD *cd)
{
  rkCDColChkGJK( cd );
  _rkCDColVolCC3DVert( cd );
}

/* for fd */
ZEDA_DEF_LIST_QUICKSORT( rkCDPlaneList, rkCDPlane )
