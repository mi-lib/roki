/* an example to check if two kinematic chains collide with each other.
 *
 * usage: cd_colchk_test [x y z]
 *  x y z: position of the box (default: 0.2 0.15 0.4)
 *
 * The collision is checked through AABB->OBB->GJK without computing collision volumes.
 * The shapes are semi-transparent and those in collision are colored in red in the output files,
 * which can be viewed by
 *  % rk_view puma_colchk.ztk box_colchk.ztk
 */
#include <roki/rk_cd.h>

/* check if a shape is in collision. */
bool shape_is_col(rkCD *cd, zShape3D *shape)
{
  rkCDPair *cp;

  zListForEach( &cd->plist, cp )
    if( cp->data.is_col &&
        ( cp->data.cell[0]->data.shape == shape || cp->data.cell[1]->data.shape == shape ) )
      return true;
  return false;
}

/* convert all shapes of a kinematic chain at the current posture to a multishape,
 * where shapes in collision are colored in red. */
zMultiShape3D *chain2mshape(rkChain *chain, rkCD *cd, zMultiShape3D *ms)
{
  zMultiShape3D *org;
  rkLink *link;
  zShape3DListCell *sc;
  zShape3D *shape;
  zOpticalInfo *oi, *red;
  int i, n;

  org = rkChainShape(chain);
  zMultiShape3DInit( ms );
  /* optical info. (the last one is for shapes in collision) */
  zMultiShape3DAllocOpticArray( ms, zMultiShape3DOpticNum(org)+1 );
  if( zMultiShape3DOpticNum(ms) != zMultiShape3DOpticNum(org)+1 ) return NULL;
  for( i=0; i<zMultiShape3DOpticNum(org); i++ ){
    if( !zOpticalInfoClone( zMultiShape3DOptic(org,i), zMultiShape3DOptic(ms,i) ) ) return NULL;
    zOpticalInfoSetOpacity( zMultiShape3DOptic(ms,i), 0.5 ); /* semi-transparent */
  }
  red = zMultiShape3DOptic(ms,i);
  zOpticalInfoCreateSimple( red, 1.0, 0.0, 0.0, (char *)"collision" );
  zOpticalInfoSetOpacity( red, 0.5 ); /* semi-transparent */
  /* shapes */
  for( n=0, i=0; i<rkChainLinkNum(chain); i++ )
    n += zListSize( rkLinkShapeList(rkChainLink(chain,i)) );
  zMultiShape3DAllocShapeArray( ms, n );
  if( zMultiShape3DShapeNum(ms) != n ) return NULL;
  for( n=0, i=0; i<rkChainLinkNum(chain); i++ ){
    link = rkChainLink(chain,i);
    zListForEach( rkLinkShapeList(link), sc ){
      if( shape_is_col( cd, sc->data ) )
        oi = red;
      else
        oi = zShape3DOptic(sc->data) ?
          zMultiShape3DOptic(ms,zShape3DOptic(sc->data)-zMultiShape3DOptic(org,0)) : NULL;
      shape = zMultiShape3DShape(ms,n); n++; /* note that zMultiShape3DShape() is a macro */
      if( !zShape3DClone( sc->data, shape, oi ) ) return NULL;
      zShape3DSetTexture( shape, NULL ); /* textures are not copied in this example */
      zShape3DXform( sc->data, rkLinkWldFrame(link), shape );
    }
  }
  return ms;
}

/* output a kinematic chain at the current posture to a ZTK file. */
bool chain_write_ztk(rkChain *chain, rkCD *cd, const char *filename)
{
  zMultiShape3D ms;
  bool ret = false;

  if( chain2mshape( chain, cd, &ms ) )
    ret = zMultiShape3DWriteZTK( &ms, filename );
  zMultiShape3DDestroy( &ms );
  return ret;
}

int main(int argc, char *argv[])
{
  rkChain puma, box;
  rkCD cd;
  rkCDPair *cp;
  zVec dis;
  zVec6D boxdis;

  /* chains */
  if( !rkChainReadZTK( &puma, "../model/puma.ztk" ) ||
      !rkChainReadZTK( &box, "../model/box.ztk" ) ) return EXIT_FAILURE;
  /* posture of PUMA */
  dis = zVecCreateList( rkChainJointSize(&puma),
    zDeg2Rad(30), zDeg2Rad(-40), zDeg2Rad(-60), zDeg2Rad(0), zDeg2Rad(45), zDeg2Rad(0) );
  rkChainFK( &puma, dis );
  /* pose of the box */
  if( argc > 3 )
    zVec3DCreate( zVec6DLin(&boxdis), atof(argv[1]), atof(argv[2]), atof(argv[3]) );
  else
    zVec3DCreate( zVec6DLin(&boxdis), 0.2, 0.15, 0.4 );
  zVec3DCreate( zVec6DAng(&boxdis), zDeg2Rad(20), zDeg2Rad(30), zDeg2Rad(10) );
  rkChainLinkJointSetDis( &box, 0, boxdis.e );
  rkChainUpdateFK( &box );

  /* collision detector */
  rkCDCreate( &cd );
  rkCDRegisterChain( &cd, &puma, RK_CD_CELL_MOVE );
  rkCDRegisterChain( &cd, &box, RK_CD_CELL_MOVE );
  rkCDUnregisterPairChain( &cd, &puma ); /* self-collision of PUMA is not checked */

  /* collision check: AABB->OBB->GJK */
  if( rkCDColChkGJK( &cd, 0 ) ){
    printf( "collision detected.\n" );
    zListForEach( &cd.plist, cp )
      if( cp->data.is_col )
        printf( " %s:%s - %s:%s\n",
          zName(cp->data.cell[0]->data.link), zName(cp->data.cell[0]->data.shape),
          zName(cp->data.cell[1]->data.link), zName(cp->data.cell[1]->data.shape) );
  } else
    printf( "no collision.\n" );

  /* output */
  chain_write_ztk( &puma, &cd, "puma_colchk.ztk" );
  chain_write_ztk( &box, &cd, "box_colchk.ztk" );

  zVecFree( dis );
  rkCDDestroy( &cd );
  rkChainDestroy( &puma );
  rkChainDestroy( &box );
  return EXIT_SUCCESS;
}
