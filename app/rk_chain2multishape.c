#include <roki/rk_chain.h>

void chain2mshapeUsage(char *cmd)
{
  eprintf( "Usage: %s <.ztk file>\n", cmd );
  eprintf( "The shapes of the chain are output to <basename>_shape.ztk.\n" );
  exit( EXIT_SUCCESS );
}

bool chain2mshapeConvert(rkChain *chain, char filename[])
{
  FILE *fp;
  int i;
  rkLink *l;
  zShape3DListCell *sc;
  zShape3D s;
  bool ret = true;

  if( !( fp = fopen( filename, "w" ) ) ){
    ZOPENERROR( filename );
    return false;
  }
  for( i=0; i<zMultiShape3DOpticNum(rkChainShape(chain)); i++ ){
    fprintf( fp, "[%s]\n", ZTK_TAG_ZEO_OPTIC );
    zOpticalInfoFPrintZTK( fp, zMultiShape3DOptic(rkChainShape(chain),i) );
  }
  for( i=0; i<rkChainLinkNum(chain); i++ ){
    l = rkChainLink(chain,i);
    zListForEach( rkLinkShapeList(l), sc ){
      if( !zShape3DClone( sc->data, &s, zShape3DOptic(sc->data) ) ){
        ret = false;
        goto TERMINATE;
      }
      zShape3DXform( sc->data, rkLinkWldFrame(l), &s );
      fprintf( fp, "[%s]\n", ZTK_TAG_ZEO_SHAPE );
      zShape3DFPrintZTK( fp, &s );
      zShape3DDestroy( &s );
    }
  }
TERMINATE:
  fclose( fp );
  return ret;
}

int main(int argc, char *argv[])
{
  rkChain chain;
  char basename[BUFSIZ], filename[BUFSIZ];
  bool ret;

  if( argc == 1 ) chain2mshapeUsage( argv[0] );
  if( !zGetBasename( argv[1], basename, BUFSIZ ) ) return EXIT_FAILURE;
  zStrCat( basename, "_shape", BUFSIZ );
  if( !zAddSuffix( basename, ZEDA_ZTK_SUFFIX, filename, BUFSIZ ) ) return EXIT_FAILURE;
  if( !rkChainReadZTK( &chain, argv[1] ) )
    return EXIT_FAILURE;
  ret = chain2mshapeConvert( &chain, filename );
  rkChainDestroy( &chain );
  return ret ? EXIT_SUCCESS : EXIT_FAILURE;
}
