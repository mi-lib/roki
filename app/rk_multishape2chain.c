#include <roki/rk_chain.h>

void mshape2chainUsage(char *cmd)
{
  eprintf( "Usage: %s <.ztk file>\n", cmd );
  eprintf( "The chain is output to <basename>_chain.ztk.\n" );
  exit( EXIT_SUCCESS );
}

bool mshape2chainConvert(zMultiShape3D *ms, char basename[])
{
  FILE *fp;
  char name[BUFSIZ], filename[BUFSIZ];
  int i;

  zStrCopy( name, basename, BUFSIZ );
  zStrCat( name, "_chain", BUFSIZ );
  if( !zAddSuffix( name, ZEDA_ZTK_SUFFIX, filename, BUFSIZ ) ) return false;
  if( !( fp = fopen( filename, "w" ) ) ){
    ZOPENERROR( filename );
    return false;
  }
  fprintf( fp, "[%s]\n", ZTK_TAG_ROKI_CHAIN );
  fprintf( fp, "name: %s\n\n", basename );
  zMultiShape3DFPrintZTK( fp, ms );
  fprintf( fp, "[%s]\n", ZTK_TAG_ROKI_LINK );
  fprintf( fp, "name: base\n" );
  for( i=0; i<zMultiShape3DShapeNum(ms); i++ )
    fprintf( fp, "shape: %s\n", zName(zMultiShape3DShape(ms,i)) );
  fclose( fp );
  return true;
}

int main(int argc, char *argv[])
{
  zMultiShape3D ms;
  char basename[BUFSIZ];
  bool ret;

  if( argc == 1 ) mshape2chainUsage( argv[0] );
  if( !zGetBasename( argv[1], basename, BUFSIZ ) ) return EXIT_FAILURE;
  if( !zMultiShape3DReadZTK( &ms, argv[1] ) )
    return EXIT_FAILURE;
  ret = mshape2chainConvert( &ms, basename );
  zMultiShape3DDestroy( &ms );
  return ret ? EXIT_SUCCESS : EXIT_FAILURE;
}
