/* an example to compute collision volumes between two kinematic chains.
 *
 * usage: cd_colvol_test [x y z]
 *  x y z: position of the box (default: 0.2 0.15 0.4)
 *
 * The collision is checked through the following stages.
 *  1. AABB (axis-aligned bounding box): coarse check
 *  2. OBB (oriented bounding box): coarse check
 *  3. GJK (Gilbert-Johnson-Keerthi algorithm): fine check
 *  4. collision volumes of the remaining pairs are computed based on the 3D cell complex.
 *
 * The results are output to the following files, where the chains are semi-transparent and
 * the collision volumes are red, which can be viewed by
 *  % rk_view puma_posed.ztk box_posed.ztk colvol.ztk
 */
#include <roki/rk_cd.h>

/* print pairs of cells in collision. */
void print_col_pair(rkCD *cd, const char *stage)
{
  rkCDPair *cp;
  int n = 0;

  printf( "[%s]\n", stage );
  zListForEach( &cd->plist, cp ){
    if( !cp->data.is_col ) continue;
    printf( " %s:%s - %s:%s\n",
      zName(cp->data.cell[0]->data.link), zName(cp->data.cell[0]->data.shape),
      zName(cp->data.cell[1]->data.link), zName(cp->data.cell[1]->data.shape) );
    n++;
  }
  printf( " (%d pairs)\n", n );
}

/* convert all shapes of a kinematic chain at the current posture to a semi-transparent multishape. */
zMultiShape3D *chain2mshape(rkChain *chain, zMultiShape3D *ms)
{
  zMultiShape3D *org;
  rkLink *link;
  zShape3DListCell *sc;
  zShape3D *shape;
  zOpticalInfo *oi;
  int i, n;

  org = rkChainShape(chain);
  zMultiShape3DInit( ms );
  /* optical info. */
  zMultiShape3DAllocOpticArray( ms, zMultiShape3DOpticNum(org) );
  if( zMultiShape3DOpticNum(ms) != zMultiShape3DOpticNum(org) ) return NULL;
  for( i=0; i<zMultiShape3DOpticNum(org); i++ ){
    if( !zOpticalInfoClone( zMultiShape3DOptic(org,i), zMultiShape3DOptic(ms,i) ) ) return NULL;
    zOpticalInfoSetOpacity( zMultiShape3DOptic(ms,i), 0.5 ); /* semi-transparent */
  }
  /* shapes */
  for( n=0, i=0; i<rkChainLinkNum(chain); i++ )
    n += zListSize( rkLinkShapeList(rkChainLink(chain,i)) );
  zMultiShape3DAllocShapeArray( ms, n );
  if( zMultiShape3DShapeNum(ms) != n ) return NULL;
  for( n=0, i=0; i<rkChainLinkNum(chain); i++ ){
    link = rkChainLink(chain,i);
    zListForEach( rkLinkShapeList(link), sc ){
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
bool chain_write_ztk(rkChain *chain, const char *filename)
{
  zMultiShape3D ms;
  bool ret = false;

  if( chain2mshape( chain, &ms ) )
    ret = zMultiShape3DWriteZTK( &ms, filename );
  zMultiShape3DDestroy( &ms );
  return ret;
}

/* output collision volumes to a ZTK file in red. */
bool colvol_write_ztk(rkCD *cd, const char *filename)
{
  zMultiShape3D ms;
  rkCDPair *cp;
  zShape3D *shape;
  char name[BUFSIZ];
  int n = 0;
  bool ret = false;

  zMultiShape3DInit( &ms );
  zMultiShape3DAllocOpticArray( &ms, 1 );
  if( zMultiShape3DOpticNum(&ms) != 1 ) goto TERMINATE;
  zOpticalInfoCreateSimple( zMultiShape3DOptic(&ms,0), 1.0, 0.0, 0.0, (char *)"red" );
  zMultiShape3DAllocShapeArray( &ms, cd->colnum );
  if( zMultiShape3DShapeNum(&ms) != cd->colnum ) goto TERMINATE;
  zListForEach( &cd->plist, cp ){
    if( !cp->data.is_col ) continue;
    shape = zMultiShape3DShape(&ms,n);
    sprintf( name, "colvol#%02d", n++ );
    if( !zShape3DQueryAssign( shape, "polyhedron" ) || !zNameSet( shape, name ) ||
        !zPH3DClone( &cp->data.colvol, zShape3DPH(shape) ) ) goto TERMINATE;
    zShape3DSetOptic( shape, zMultiShape3DOptic(&ms,0) );
  }
  ret = zMultiShape3DWriteZTK( &ms, filename );
 TERMINATE:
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

  /* each stage of the collision check (just for illustration) */
  rkCDColChkAABB( &cd, 0 ); print_col_pair( &cd, "AABB" );
  rkCDColChkOBB( &cd, 0 );  print_col_pair( &cd, "AABB->OBB" );
  rkCDColChkGJK( &cd, 0 );  print_col_pair( &cd, "AABB->OBB->GJK" );
  /* collision volume: AABB->OBB->GJK->3D cell complex */
  rkCDColVolCC3D( &cd ); print_col_pair( &cd, "AABB->OBB->GJK->CC3D" );
  zListForEach( &cd.plist, cp ){
    if( !cp->data.is_col ) continue;
    printf( "%s:%s - %s:%s\n",
      zName(cp->data.cell[0]->data.link), zName(cp->data.cell[0]->data.shape),
      zName(cp->data.cell[1]->data.link), zName(cp->data.cell[1]->data.shape) );
    printf( " volume = %g\n", zPH3DVolume( &cp->data.colvol ) );
    printf( " center = " ); zVec3DPrint( &cp->data.center );
    printf( " normal = " ); zVec3DPrint( &cp->data.norm );
  }

  /* output */
  chain_write_ztk( &puma, "puma_posed.ztk" );
  chain_write_ztk( &box, "box_posed.ztk" );
  colvol_write_ztk( &cd, "colvol.ztk" );

  zVecFree( dis );
  rkCDDestroy( &cd );
  rkChainDestroy( &puma );
  rkChainDestroy( &box );
  return EXIT_SUCCESS;
}
